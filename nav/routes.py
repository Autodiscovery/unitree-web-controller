"""
Flask Blueprint registering REST API routes for:
  - Waypoint Navigation, Mapping, Localization, Missions (/api/nav/*)
  - On-Robot Offline Voice Control (/api/voice/*)
  - Multi-Robot Profile metadata (/api/robot/profile)
"""

from flask import Blueprint, Response, jsonify, request


def create_controller_blueprint(get_context):
    """
    `get_context()` returns a dict with keys:
      robot_profile, robot_controller, map_store, slam_backend, mission_runner, voice_manager
    """
    bp = Blueprint("unitree_controller_ext", __name__)

    # ---------------- Robot Profile ----------------
    @bp.route("/api/robot/profile")
    def api_robot_profile():
        ctx = get_context()
        prof = ctx.get("robot_profile")
        if prof is None:
            return jsonify({"error": "No robot profile loaded"}), 500
        return jsonify(prof.to_public_dict())

    # ---------------- Navigation State & Cloud ----------------
    @bp.route("/api/nav/status")
    def api_nav_status():
        ctx = get_context()
        slam = ctx.get("slam_backend")
        runner = ctx.get("mission_runner")
        store = ctx.get("map_store")
        if slam is None or runner is None or store is None:
            return jsonify({"available": False, "error": "Navigation not enabled for this robot"}), 200
        map_id = slam.get_active_map_id()
        return jsonify({
            "available": True,
            "slam": slam.get_status(),
            "mission": runner.get_status(),
            "maps": store.list_maps(),
            "waypoints": store.list_waypoints(map_id) if map_id else [],
            "missions": store.list_missions(map_id) if map_id else [],
        })

    @bp.route("/api/nav/cloud")
    def api_nav_cloud():
        ctx = get_context()
        slam = ctx.get("slam_backend")
        if slam is None:
            return jsonify({"points": [], "live_scan": []})
        return jsonify({
            "points": slam.get_display_cloud(),
            "live_scan": slam.get_live_scan_world(),
            "pose": slam.get_robot_pose().to_dict(),
        })

    @bp.route("/api/nav/map_grid.png")
    def api_nav_map_grid_png():
        """Serve the active map's 2D occupancy grid as a transparent RGBA PNG for crisp 2D floorplan overlay."""
        ctx = get_context()
        slam = ctx.get("slam_backend")
        if slam is None:
            return Response(status=204)
        grid, _ = slam.get_active_map_grid()
        if grid is None:
            return Response(status=204)
        import cv2
        import numpy as np

        h, w = grid.shape
        rgba = np.zeros((h, w, 4), dtype=np.uint8)
        free = grid >= 220
        occ = grid < 127
        # Free space: subtle slate tint; Walls/obstacles: crisp cyan-white
        rgba[free] = [30, 41, 59, 145]
        rgba[occ] = [248, 250, 252, 235]
        ok, buf = cv2.imencode(".png", cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGRA))
        if not ok:
            return Response(status=500)
        return Response(buf.tobytes(), mimetype="image/png", headers={"Cache-Control": "no-store"})

    # ---------------- Mapping ----------------
    @bp.route("/api/nav/mapping/start", methods=["POST"])
    def api_nav_mapping_start():
        slam = get_context().get("slam_backend")
        if slam is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        return jsonify(slam.start_mapping())

    @bp.route("/api/nav/mapping/stop", methods=["POST"])
    def api_nav_mapping_stop():
        slam = get_context().get("slam_backend")
        if slam is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        body = request.get_json(silent=True) or {}
        save_name = body.get("name")
        res = slam.stop_mapping(save_name=save_name)
        return jsonify(res), (200 if res.get("ok") else 400)

    # ---------------- Maps CRUD + Import/Export ----------------
    @bp.route("/api/nav/maps")
    def api_nav_maps_list():
        store = get_context().get("map_store")
        if store is None:
            return jsonify([])
        return jsonify(store.list_maps())

    @bp.route("/api/nav/maps/<map_id>/load", methods=["POST"])
    def api_nav_maps_load(map_id):
        ctx = get_context()
        slam = ctx.get("slam_backend")
        runner = ctx.get("mission_runner")
        if slam is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        if runner is not None:
            runner.stop_mission()
        try:
            res = slam.load_map(map_id)
            return jsonify(res)
        except FileNotFoundError as exc:
            return jsonify({"ok": False, "error": str(exc)}), 404

    @bp.route("/api/nav/maps/<map_id>", methods=["DELETE"])
    def api_nav_maps_delete(map_id):
        store = get_context().get("map_store")
        if store is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        store.delete_map(map_id)
        return jsonify({"ok": True})

    @bp.route("/api/nav/maps/<map_id>/export")
    def api_nav_maps_export(map_id):
        store = get_context().get("map_store")
        if store is None:
            return jsonify({"error": "Navigation unavailable"}), 400
        try:
            data = store.export_map_zip(map_id)
            return Response(
                data,
                mimetype="application/zip",
                headers={"Content-Disposition": f'attachment; filename="{map_id}.zip"'},
            )
        except FileNotFoundError as exc:
            return jsonify({"error": str(exc)}), 404

    @bp.route("/api/nav/maps/import", methods=["POST"])
    def api_nav_maps_import():
        store = get_context().get("map_store")
        if store is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        raw = request.files["file"].read() if "file" in request.files else request.get_data()
        name = request.form.get("name") or request.args.get("name")
        try:
            meta = store.import_map_zip(raw, override_name=name)
            return jsonify({"ok": True, "map": meta})
        except Exception as exc:
            return jsonify({"ok": False, "error": str(exc)}), 400

    # ---------------- Localization ----------------
    @bp.route("/api/nav/localize/initial_pose", methods=["POST"])
    def api_nav_localize_pose():
        slam = get_context().get("slam_backend")
        if slam is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        body = request.get_json(silent=True) or {}
        res = slam.set_initial_pose(
            float(body.get("x", 0.0)),
            float(body.get("y", 0.0)),
            float(body.get("yaw", 0.0)),
        )
        return jsonify(res), (200 if res.get("ok") else 400)

    @bp.route("/api/nav/localize/stop", methods=["POST"])
    def api_nav_localize_stop():
        ctx = get_context()
        if ctx.get("mission_runner"):
            ctx["mission_runner"].stop_mission()
        slam = ctx.get("slam_backend")
        if slam is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        return jsonify(slam.stop_localization())

    # ---------------- Waypoints ----------------
    @bp.route("/api/nav/waypoints", methods=["GET", "POST"])
    def api_nav_waypoints():
        ctx = get_context()
        store, slam = ctx.get("map_store"), ctx.get("slam_backend")
        if store is None or slam is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        map_id = request.args.get("map_id") or slam.get_active_map_id()
        if not map_id:
            return jsonify({"ok": False, "error": "No active map loaded"}), 400

        if request.method == "GET":
            return jsonify(store.list_waypoints(map_id))

        body = request.get_json(silent=True) or {}
        wp = store.add_waypoint(
            map_id,
            x=float(body.get("x", 0.0)),
            y=float(body.get("y", 0.0)),
            yaw=float(body.get("yaw", 0.0)),
            name=body.get("name"),
            dwell_sec=float(body.get("dwell_sec", 0.0)),
            arrival_action=body.get("arrival_action"),
        )
        return jsonify({"ok": True, "waypoint": wp})

    @bp.route("/api/nav/waypoints/drop_here", methods=["POST"])
    def api_nav_waypoint_drop_here():
        runner = get_context().get("mission_runner")
        if runner is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        body = request.get_json(silent=True) or {}
        ok, msg, wp = runner.drop_waypoint_here(name=body.get("name"))
        return jsonify({"ok": ok, "message": msg, "waypoint": wp}), (200 if ok else 400)

    @bp.route("/api/nav/waypoints/<wp_id>", methods=["PUT", "DELETE"])
    def api_nav_waypoint_item(wp_id):
        ctx = get_context()
        store, slam = ctx.get("map_store"), ctx.get("slam_backend")
        map_id = request.args.get("map_id") or (slam.get_active_map_id() if slam else None)
        if not map_id:
            return jsonify({"ok": False, "error": "No active map loaded"}), 400
        if request.method == "DELETE":
            store.delete_waypoint(map_id, wp_id)
            return jsonify({"ok": True})
        body = request.get_json(silent=True) or {}
        updated = store.update_waypoint(map_id, wp_id, body)
        if updated is None:
            return jsonify({"ok": False, "error": "Waypoint not found"}), 404
        return jsonify({"ok": True, "waypoint": updated})

    # ---------------- Missions CRUD & Execution ----------------
    @bp.route("/api/nav/missions", methods=["GET", "POST"])
    def api_nav_missions():
        ctx = get_context()
        store, slam = ctx.get("map_store"), ctx.get("slam_backend")
        if store is None or slam is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        map_id = request.args.get("map_id") or slam.get_active_map_id()
        if not map_id:
            return jsonify({"ok": False, "error": "No active map loaded"}), 400
        if request.method == "GET":
            return jsonify(store.list_missions(map_id))
        body = request.get_json(silent=True) or {}
        mission = store.save_mission(
            map_id=map_id,
            name=body.get("name") or "New Mission",
            waypoint_ids=body.get("waypoint_ids") or [],
            repeat=bool(body.get("repeat", False)),
            repeat_count=int(body.get("repeat_count", -1)),
            ping_pong=bool(body.get("ping_pong", False)),
            dwell_sec=float(body.get("dwell_sec", 0.0)),
            max_linear_speed=float(body.get("max_linear_speed", 0.45)),
            obstacle_avoidance=bool(body.get("obstacle_avoidance", True)),
            mission_id=body.get("id"),
        )
        return jsonify({"ok": True, "mission": mission})

    @bp.route("/api/nav/missions/<mission_id>", methods=["DELETE"])
    def api_nav_mission_delete(mission_id):
        ctx = get_context()
        store, slam = ctx.get("map_store"), ctx.get("slam_backend")
        map_id = request.args.get("map_id") or (slam.get_active_map_id() if slam else None)
        if not map_id:
            return jsonify({"ok": False, "error": "No active map loaded"}), 400
        store.delete_mission(map_id, mission_id)
        return jsonify({"ok": True})

    @bp.route("/api/nav/mission/run", methods=["POST"])
    def api_nav_mission_run():
        ctx = get_context()
        runner = ctx.get("mission_runner")
        if runner is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        fc = ctx.get("follow_controller")
        if fc is not None and fc.is_running():
            fc.stop(reason="nav_mission")
        body = request.get_json(silent=True) or {}
        ok, msg = runner.run_mission(
            mission_ref=body.get("mission_id") or body.get("mission"),
            repeat_override=body.get("repeat"),
        )
        return jsonify({"ok": ok, "message": msg, "status": runner.get_status()}), (200 if ok else 400)

    @bp.route("/api/nav/mission/pause", methods=["POST"])
    def api_nav_mission_pause():
        runner = get_context().get("mission_runner")
        if runner is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        ok, msg = runner.pause_mission(reason="web_ui")
        return jsonify({"ok": ok, "message": msg, "status": runner.get_status()}), (200 if ok else 400)

    @bp.route("/api/nav/mission/continue", methods=["POST"])
    def api_nav_mission_continue():
        ctx = get_context()
        runner = ctx.get("mission_runner")
        if runner is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        fc = ctx.get("follow_controller")
        if fc is not None and fc.is_running():
            fc.stop(reason="nav_mission")
        ok, msg = runner.continue_mission()
        return jsonify({"ok": ok, "message": msg, "status": runner.get_status()}), (200 if ok else 400)

    @bp.route("/api/nav/mission/stop", methods=["POST"])
    def api_nav_mission_stop():
        runner = get_context().get("mission_runner")
        if runner is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        ok, msg = runner.stop_mission()
        return jsonify({"ok": ok, "message": msg, "status": runner.get_status()})

    @bp.route("/api/nav/goto_waypoint", methods=["POST"])
    def api_nav_goto_waypoint():
        ctx = get_context()
        runner = ctx.get("mission_runner")
        if runner is None:
            return jsonify({"ok": False, "error": "Navigation unavailable"}), 400
        fc = ctx.get("follow_controller")
        if fc is not None and fc.is_running():
            fc.stop(reason="nav_goto_waypoint")
        body = request.get_json(silent=True) or {}
        wp_ref = body.get("waypoint") or body.get("wp_id") or body.get("index")
        if wp_ref is None:
            return jsonify({"ok": False, "error": "Missing waypoint reference"}), 400
        ok, msg = runner.goto_waypoint(wp_ref)
        return jsonify({"ok": ok, "message": msg, "status": runner.get_status()}), (200 if ok else 400)

    # ---------------- On-Robot Voice Control ----------------
    @bp.route("/api/voice/status")
    def api_voice_status():
        vm = get_context().get("voice_manager")
        if vm is None:
            return jsonify({"enabled": False, "error": "Voice control unavailable for this robot"})
        return jsonify(vm.get_status())

    @bp.route("/api/voice/config", methods=["POST"])
    def api_voice_config():
        vm = get_context().get("voice_manager")
        if vm is None:
            return jsonify({"ok": False, "error": "Voice control unavailable"}), 400
        body = request.get_json(silent=True) or {}
        st = vm.update_config(body)
        return jsonify({"ok": True, "status": st})

    @bp.route("/api/voice/test_command", methods=["POST"])
    def api_voice_test_command():
        vm = get_context().get("voice_manager")
        if vm is None:
            return jsonify({"ok": False, "error": "Voice control unavailable"}), 400
        body = request.get_json(silent=True) or {}
        text = str(body.get("text", "")).strip()
        if not text:
            return jsonify({"ok": False, "error": "Missing 'text'"}), 400
        res = vm.handle_text(text)
        return jsonify(res), (200 if res.get("ok") else 400)

    @bp.route("/api/voice/wake_word/set", methods=["POST"])
    def api_voice_wake_set():
        vm = get_context().get("voice_manager")
        if vm is None:
            return jsonify({"ok": False, "error": "Voice control unavailable"}), 400
        body = request.get_json(silent=True) or {}
        phrase = str(body.get("wake_word", "")).strip()
        thresh = body.get("acoustic_threshold")
        res = vm.set_wake_word(phrase, acoustic_threshold=thresh)
        return jsonify(res), (200 if res.get("ok") else 400)

    @bp.route("/api/voice/wake_word/record", methods=["POST"])
    def api_voice_wake_record():
        vm = get_context().get("voice_manager")
        if vm is None:
            return jsonify({"ok": False, "error": "Voice control unavailable"}), 400
        body = request.get_json(silent=True) or {}
        label = body.get("label") or None
        duration = float(body.get("duration_sec", 3.0))
        res = vm.record_wake_word_on_robot(label=label, duration_sec=duration)
        return jsonify(res), (200 if res.get("ok") else 400)

    @bp.route("/api/voice/wake_word/upload", methods=["POST"])
    def api_voice_wake_upload():
        vm = get_context().get("voice_manager")
        if vm is None:
            return jsonify({"ok": False, "error": "Voice control unavailable"}), 400
        raw = request.files["file"].read() if "file" in request.files else request.get_data()
        label = request.form.get("label") or request.args.get("label") or None
        res = vm.enroll_wake_word_wav(raw, label=label)
        return jsonify(res), (200 if res.get("ok") else 400)

    @bp.route("/api/voice/wake_word/samples/<sample_id>", methods=["DELETE"])
    def api_voice_wake_delete(sample_id):
        vm = get_context().get("voice_manager")
        if vm is None:
            return jsonify({"ok": False, "error": "Voice control unavailable"}), 400
        return jsonify(vm.delete_wake_word_sample(sample_id))

    @bp.route("/api/voice/wake_word/reset", methods=["POST"])
    def api_voice_wake_reset():
        vm = get_context().get("voice_manager")
        if vm is None:
            return jsonify({"ok": False, "error": "Voice control unavailable"}), 400
        return jsonify(vm.reset_wake_word())

    return bp
