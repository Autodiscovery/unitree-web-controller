"""
Flask REST API Blueprint for "Follow Me" mode (/api/follow/*).
"""

from flask import Blueprint, jsonify, request


def create_follow_blueprint(follow_controller_or_getter) -> Blueprint:
    bp = Blueprint("follow_api", __name__)

    def _ctrl():
        return follow_controller_or_getter() if callable(follow_controller_or_getter) else follow_controller_or_getter

    @bp.route("/api/follow/status", methods=["GET"])
    def follow_status():
        fc = _ctrl()
        if fc is None:
            return jsonify({"active": False, "state": "unavailable", "error": "Follow Me not initialized"}), 503
        return jsonify(fc.get_status())

    @bp.route("/api/follow/start", methods=["POST"])
    def follow_start():
        fc = _ctrl()
        if fc is None:
            return jsonify({"ok": False, "error": "Follow Me not initialized"}), 503
        data = request.get_json(silent=True) or {}
        target_dist = data.get("target_distance_m")
        auto_walk = data.get("auto_enter_walk")
        ok, msg = fc.start(target_distance_m=target_dist, auto_enter_walk=auto_walk)
        return jsonify({"ok": ok, "message": msg, "status": fc.get_status()}), (200 if ok else 400)

    @bp.route("/api/follow/stop", methods=["POST"])
    def follow_stop():
        fc = _ctrl()
        if fc is None:
            return jsonify({"ok": False, "error": "Follow Me not initialized"}), 503
        ok, msg = fc.stop(reason="web_ui")
        return jsonify({"ok": ok, "message": msg, "status": fc.get_status()})

    @bp.route("/api/follow/config", methods=["POST"])
    def follow_config():
        fc = _ctrl()
        if fc is None:
            return jsonify({"ok": False, "error": "Follow Me not initialized"}), 503
        data = request.get_json(silent=True) or {}
        st = fc.update_config(data)
        return jsonify({"ok": True, "status": st})

    return bp
