/*
 * Unitree Web Controller — Navigation (SLAM / Waypoints / Missions / Obstacle Avoidance)
 * & On-Robot Offline Voice Control UI Panels.
 *
 * Self-contained module injected into templates/index_g1.html.
 */
(function () {
    "use strict";

    // ---------------- Shared Styles ----------------
    const style = document.createElement("style");
    style.textContent = `
        .uvc-btn {
            display: inline-flex; align-items: center; gap: 6px;
            padding: 7px 12px; border-radius: 10px; border: 1px solid rgba(255,255,255,0.16);
            background: rgba(15, 23, 42, 0.72); color: #e2e8f0;
            font-size: 12px; font-weight: 600; cursor: pointer;
            backdrop-filter: blur(10px); transition: all .15s ease;
        }
        .uvc-btn:hover { background: rgba(56, 189, 248, 0.22); border-color: rgba(56, 189, 248, 0.55); }
        .uvc-btn.active { background: rgba(14, 165, 233, 0.35); border-color: #38bdf8; color: #fff; }
        .uvc-dot { width: 8px; height: 8px; border-radius: 50%; background: #64748b; display: inline-block; }
        .uvc-dot.ok { background: #22c55e; box-shadow: 0 0 8px #22c55e; }
        .uvc-dot.warn { background: #f59e0b; box-shadow: 0 0 8px #f59e0b; }
        .uvc-dot.err { background: #ef4444; box-shadow: 0 0 8px #ef4444; }

        .uvc-popup {
            position: fixed; z-index: 1200; display: none; flex-direction: column;
            background: rgba(10, 15, 28, 0.93); color: #e2e8f0;
            border: 1px solid rgba(148, 163, 184, 0.25); border-radius: 14px;
            box-shadow: 0 20px 50px rgba(0,0,0,0.65); backdrop-filter: blur(16px);
            font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
            overflow: hidden;
        }
        .uvc-popup.visible { display: flex; }
        .uvc-hdr {
            display: flex; align-items: center; justify-content: space-between;
            padding: 10px 14px; background: rgba(30, 41, 59, 0.75);
            border-bottom: 1px solid rgba(148, 163, 184, 0.18); cursor: move; user-select: none;
        }
        .uvc-hdr-title { font-size: 13px; font-weight: 700; display: flex; align-items: center; gap: 8px; }
        .uvc-close {
            background: none; border: none; color: #94a3b8; font-size: 18px;
            cursor: pointer; padding: 0 4px; line-height: 1;
        }
        .uvc-close:hover { color: #fff; }

        .uvc-stepper {
            display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px;
            padding: 8px 12px; background: rgba(15, 23, 42, 0.6);
            border-bottom: 1px solid rgba(148, 163, 184, 0.14);
        }
        .uvc-step {
            padding: 6px 8px; border-radius: 8px; border: 1px solid rgba(148, 163, 184, 0.2);
            background: rgba(30, 41, 59, 0.5); color: #94a3b8; font-size: 11px; font-weight: 600;
            cursor: pointer; text-align: center;
        }
        .uvc-step.current { border-color: #f59e0b; color: #fde68a; background: rgba(245, 158, 11, 0.15); }
        .uvc-step.done { border-color: #22c55e; color: #bbf7d0; background: rgba(34, 197, 94, 0.14); }

        .uvc-nav-body { display: grid; grid-template-columns: 1.25fr 1fr; gap: 10px; padding: 10px 12px; height: 520px; }
        .uvc-canvas-wrap {
            position: relative; background: #050811; border: 1px solid rgba(148, 163, 184, 0.2);
            border-radius: 10px; overflow: hidden; display: flex; flex-direction: column;
        }
        .uvc-canvas-wrap canvas { width: 100%; height: 100%; display: block; cursor: crosshair; }
        .uvc-canvas-bar {
            position: absolute; bottom: 8px; left: 8px; right: 8px;
            display: flex; justify-content: space-between; align-items: center;
            font-size: 11px; color: #cbd5e1; pointer-events: none;
            background: rgba(5, 8, 17, 0.72); padding: 4px 8px; border-radius: 6px;
        }
        .uvc-side { overflow-y: auto; display: flex; flex-direction: column; gap: 10px; padding-right: 2px; }
        .uvc-card {
            background: rgba(30, 41, 59, 0.55); border: 1px solid rgba(148, 163, 184, 0.16);
            border-radius: 10px; padding: 10px; display: flex; flex-direction: column; gap: 8px;
        }
        .uvc-card h4 { margin: 0; font-size: 12px; color: #38bdf8; text-transform: uppercase; letter-spacing: .4px; }
        .uvc-row { display: flex; gap: 6px; align-items: center; flex-wrap: wrap; }
        .uvc-input {
            flex: 1; min-width: 80px; background: rgba(15, 23, 42, 0.9); color: #f8fafc;
            border: 1px solid rgba(148, 163, 184, 0.25); border-radius: 7px; padding: 6px 8px; font-size: 12px;
        }
        .uvc-act {
            padding: 6px 10px; border-radius: 7px; border: 1px solid rgba(148, 163, 184, 0.25);
            background: rgba(51, 65, 85, 0.8); color: #f1f5f9; font-size: 11.5px; font-weight: 600; cursor: pointer;
        }
        .uvc-act:hover { background: rgba(71, 85, 105, 0.95); }
        .uvc-act.primary { background: #0284c7; border-color: #38bdf8; color: #fff; }
        .uvc-act.success { background: #15803d; border-color: #22c55e; color: #fff; }
        .uvc-act.warn { background: #b45309; border-color: #f59e0b; color: #fff; }
        .uvc-act.danger { background: #b91c1c; border-color: #ef4444; color: #fff; }
        .uvc-list { display: flex; flex-direction: column; gap: 5px; max-height: 145px; overflow-y: auto; }
        .uvc-item {
            display: flex; align-items: center; justify-content: space-between; gap: 6px;
            padding: 5px 8px; border-radius: 7px; background: rgba(15, 23, 42, 0.7);
            font-size: 11.5px; border: 1px solid rgba(148, 163, 184, 0.12);
        }
        .uvc-badge {
            display: inline-block; padding: 2px 7px; border-radius: 999px; font-size: 10.5px; font-weight: 700;
            background: rgba(100, 116, 139, 0.35); color: #e2e8f0;
        }
        .uvc-badge.green { background: rgba(34, 197, 94, 0.25); color: #86efac; }
        .uvc-badge.amber { background: rgba(245, 158, 11, 0.25); color: #fde68a; }
        .uvc-badge.red { background: rgba(239, 68, 68, 0.28); color: #fca5a5; }
        .uvc-badge.blue { background: rgba(56, 189, 248, 0.25); color: #7dd3fc; }

        .uvc-voice-body { padding: 12px; display: flex; flex-direction: column; gap: 10px; max-height: 540px; overflow-y: auto; }
        .uvc-meter { width: 100%; height: 6px; background: rgba(15,23,42,0.85); border-radius: 99px; overflow: hidden; }
        .uvc-meter-fill { height: 100%; width: 0%; background: linear-gradient(90deg, #22c55e, #38bdf8); transition: width .1s linear; }
        .uvc-chips { display: flex; flex-wrap: wrap; gap: 4px; }
        .uvc-chip {
            font-size: 10.5px; padding: 3px 7px; border-radius: 6px;
            background: rgba(15, 23, 42, 0.75); border: 1px solid rgba(148, 163, 184, 0.18);
            color: #cbd5e1; cursor: pointer;
        }
        .uvc-chip:hover { border-color: #38bdf8; color: #fff; }
        .uvc-log {
            background: rgba(5, 8, 17, 0.85); border: 1px solid rgba(148, 163, 184, 0.15);
            border-radius: 8px; padding: 8px; font-family: ui-monospace, monospace; font-size: 11px;
            max-height: 150px; overflow-y: auto; display: flex; flex-direction: column; gap: 4px;
        }
        .uvc-check { display: inline-flex; align-items: center; gap: 5px; font-size: 11.5px; cursor: pointer; }
    `;
    document.head.appendChild(style);

    // ---------------- State ----------------
    let navTab = "map"; // "map" | "localize" | "mission"
    let navData = { available: true, slam: {}, mission: {}, maps: [], waypoints: [], missions: [] };
    let cloudData = { points: [], live_scan: [], pose: { x: 0, y: 0, yaw: 0 } };
    let voiceData = {};
    let viewCenter = { x: 0, y: 0 };
    let viewScale = 42; // pixels per meter
    let dragPose = null; // {x0, y0, x1, y1}

    // ---------------- Header Buttons ----------------
    const hdrActions = document.querySelector("#mainHeader .header-actions");
    if (!hdrActions) return;

    const navBtn = document.createElement("button");
    navBtn.className = "uvc-btn";
    navBtn.id = "uvcNavToggleBtn";
    navBtn.title = "Waypoint Navigation, Mapping & Obstacle Avoidance (Shortcut: N)";
    navBtn.innerHTML = `<span class="uvc-dot" id="uvcNavDot"></span><span>Navigation</span>`;

    const voiceBtn = document.createElement("button");
    voiceBtn.className = "uvc-btn";
    voiceBtn.id = "uvcVoiceToggleBtn";
    voiceBtn.title = "On-Robot Offline Voice Control (Shortcut: V)";
    voiceBtn.innerHTML = `<span class="uvc-dot" id="uvcVoiceDot"></span><span>Voice (Robot)</span>`;

    const helpBtn = document.getElementById("helpToggleBtn");
    hdrActions.insertBefore(navBtn, helpBtn || null);
    hdrActions.insertBefore(voiceBtn, helpBtn || null);

    // ---------------- Navigation Popup ----------------
    const navPopup = document.createElement("div");
    navPopup.className = "uvc-popup";
    navPopup.id = "uvcNavPopup";
    navPopup.style.cssText = "width: 820px; top: 72px; left: 32px;";
    navPopup.innerHTML = `
        <div class="uvc-hdr" id="uvcNavDrag">
            <div class="uvc-hdr-title">
                <span class="uvc-dot" id="uvcNavHdrDot"></span>
                <span>Waypoint Navigation &amp; SLAM</span>
                <span class="uvc-badge blue" id="uvcNavStateBadge">IDLE</span>
                <span class="uvc-badge" id="uvcNavObsBadge">OBS: CLEAR</span>
            </div>
            <button class="uvc-close" id="uvcNavClose" title="Close">×</button>
        </div>
        <div class="uvc-stepper">
            <button class="uvc-step current" data-step="map" id="uvcStepMap">1. Map Environment</button>
            <button class="uvc-step" data-step="localize" id="uvcStepLoc">2. Localize Robot</button>
            <button class="uvc-step" data-step="mission" id="uvcStepMis">3. Waypoints &amp; Missions</button>
        </div>
        <div class="uvc-nav-body">
            <div class="uvc-canvas-wrap">
                <div style="position:absolute;top:8px;left:8px;right:8px;z-index:5;display:flex;gap:5px;justify-content:space-between;pointer-events:none;">
                    <div style="display:flex;gap:5px;pointer-events:auto;">
                        <button class="uvc-act primary" id="uvcView2dBtn" type="button" style="padding:4px 8px;font-size:10.5px;">2D Map</button>
                        <button class="uvc-act" id="uvcView3dBtn" type="button" style="padding:4px 8px;font-size:10.5px;">3D Cloud (CRUSH)</button>
                    </div>
                    <div style="display:flex;gap:5px;pointer-events:auto;">
                        <button class="uvc-act" id="uvcFitMapBtn" type="button" style="padding:4px 8px;font-size:10.5px;">Fit Map</button>
                        <button class="uvc-act" id="uvcCenterRobotBtn" type="button" style="padding:4px 8px;font-size:10.5px;">Center Robot</button>
                    </div>
                </div>
                <canvas id="uvcMapCanvas" width="480" height="500"></canvas>
                <div id="uvcMap3dWrap" style="display:none;width:100%;height:100%;position:relative;"></div>
                <div class="uvc-canvas-bar">
                    <span id="uvcCanvasHint">Scroll: Zoom · Right-drag: Pan · Left-drag: Pose / WP</span>
                    <span id="uvcPoseReadout">Pose: (0.00, 0.00, 0°)</span>
                </div>
            </div>
            <div class="uvc-side">
                <!-- STEP 1: MAPPING -->
                <div id="uvcPaneMap">
                    <div class="uvc-card">
                        <h4>Build New Map</h4>
                        <div class="uvc-row">
                            <button class="uvc-act primary" id="uvcStartMapBtn">Start Mapping</button>
                            <input class="uvc-input" id="uvcMapNameInput" placeholder="Map name (e.g. Lab Floor 1)" />
                            <button class="uvc-act success" id="uvcStopSaveMapBtn">Stop &amp; Save</button>
                        </div>
                        <div style="font-size:11px;color:#94a3b8" id="uvcMapStats">LiDAR: waiting · Points: 0</div>
                    </div>
                    <div class="uvc-card" style="margin-top:8px;">
                        <div class="uvc-row" style="justify-content:space-between;">
                            <h4>Saved Maps (On Robot)</h4>
                            <label class="uvc-act" style="cursor:pointer;">
                                Import .zip <input type="file" id="uvcImportZip" accept=".zip" style="display:none;" />
                            </label>
                        </div>
                        <div class="uvc-list" id="uvcMapsList"></div>
                    </div>
                </div>

                <!-- STEP 2: LOCALIZATION -->
                <div id="uvcPaneLoc" style="display:none;">
                    <div class="uvc-card">
                        <h4>Initial Pose (Drag on Map or Enter)</h4>
                        <div class="uvc-row">
                            <input class="uvc-input" id="uvcLocX" type="number" step="0.1" value="0" placeholder="X (m)" />
                            <input class="uvc-input" id="uvcLocY" type="number" step="0.1" value="0" placeholder="Y (m)" />
                            <input class="uvc-input" id="uvcLocYaw" type="number" step="5" value="0" placeholder="Yaw (deg)" />
                        </div>
                        <div class="uvc-row">
                            <button class="uvc-act success" id="uvcSetPoseBtn">Set Pose &amp; Localize</button>
                            <button class="uvc-act danger" id="uvcStopLocBtn">Stop Localization</button>
                        </div>
                        <div style="font-size:11px;color:#94a3b8" id="uvcLocStatus">Status: Not localized</div>
                    </div>
                </div>

                <!-- STEP 3: WAYPOINTS & MISSIONS -->
                <div id="uvcPaneMis" style="display:none;">
                    <div class="uvc-card">
                        <div class="uvc-row" style="justify-content:space-between;">
                            <h4>Waypoints</h4>
                            <button class="uvc-act primary" id="uvcDropWpBtn">+ Drop WP at Robot</button>
                        </div>
                        <div style="font-size:11px;color:#94a3b8">Tip: Click &amp; drag on map to place a waypoint with heading.</div>
                        <div class="uvc-list" id="uvcWpList"></div>
                    </div>
                    <div class="uvc-card" style="margin-top:8px;">
                        <h4>Create / Run Mission</h4>
                        <div class="uvc-row">
                            <input class="uvc-input" id="uvcMissionName" placeholder="Mission name (e.g. Patrol Loop)" />
                            <button class="uvc-act primary" id="uvcSaveMissionBtn">Save Mission</button>
                        </div>
                        <div class="uvc-row">
                            <label class="uvc-check"><input type="checkbox" id="uvcMissionRepeat" checked /> Repeat Loop</label>
                            <label class="uvc-check"><input type="checkbox" id="uvcMissionAvoid" checked /> Obstacle Avoidance</label>
                            <label class="uvc-check">Speed <input class="uvc-input" id="uvcMissionSpeed" type="number" step="0.05" value="0.45" style="width:58px;flex:none;" /> m/s</label>
                        </div>
                        <div class="uvc-list" id="uvcMissionList"></div>
                        <div class="uvc-row" style="margin-top:4px;">
                            <button class="uvc-act success" id="uvcRunMissionBtn">Run</button>
                            <button class="uvc-act warn" id="uvcPauseMissionBtn">Pause</button>
                            <button class="uvc-act primary" id="uvcContinueMissionBtn">Continue</button>
                            <button class="uvc-act danger" id="uvcStopMissionBtn">Stop</button>
                        </div>
                        <div style="font-size:11px;color:#cbd5e1" id="uvcMissionMsg">Idle</div>
                    </div>
                </div>
            </div>
        </div>
    `;
    document.body.appendChild(navPopup);

    // ---------------- Voice Popup ----------------
    const voicePopup = document.createElement("div");
    voicePopup.className = "uvc-popup";
    voicePopup.id = "uvcVoicePopup";
    voicePopup.style.cssText = "width: 440px; top: 72px; right: 24px;";
    voicePopup.innerHTML = `
        <div class="uvc-hdr" id="uvcVoiceDrag">
            <div class="uvc-hdr-title">
                <span class="uvc-dot" id="uvcVoiceHdrDot"></span>
                <span>On-Robot Offline Voice Control</span>
                <span class="uvc-badge blue" id="uvcVoiceStateBadge">READY</span>
            </div>
            <button class="uvc-close" id="uvcVoiceClose" title="Close">×</button>
        </div>
        <div class="uvc-voice-body">
            <div class="uvc-card">
                <h4>Robot Microphone &amp; ASR (Runs on PC2)</h4>
                <div style="font-size:11.5px;color:#cbd5e1" id="uvcVoiceMeta">Mic: -- · ASR: --</div>
                <div id="uvcVoiceMicWarn" style="display:none;font-size:11px;color:#fde68a;background:rgba(180,83,9,0.22);border:1px solid rgba(245,158,11,0.35);border-radius:6px;padding:5px 7px;"></div>
                <div class="uvc-meter"><div class="uvc-meter-fill" id="uvcVoiceMeter"></div></div>
                <div class="uvc-row">
                    <label class="uvc-check"><input type="checkbox" id="uvcVoiceMute" /> Mute</label>
                    <label class="uvc-check"><input type="checkbox" id="uvcVoiceWake" checked /> Wake Word (<span id="uvcVoiceWakeLabel">robot</span>)</label>
                    <label class="uvc-check"><input type="checkbox" id="uvcVoiceConfirmLie" checked /> Confirm "Lie Down"</label>
                    <label class="uvc-check"><input type="checkbox" id="uvcVoiceAutoWalk" /> Auto-Walk</label>
                </div>
                <div class="uvc-row">
                    <label class="uvc-check">Step <input class="uvc-input" id="uvcVoiceStep" type="number" step="0.05" value="0.35" style="width:62px;flex:none;" /> m</label>
                    <label class="uvc-check">Turn <input class="uvc-input" id="uvcVoiceTurn" type="number" step="5" value="90" style="width:58px;flex:none;" />°</label>
                    <button class="uvc-act primary" id="uvcVoiceApplyBtn">Apply</button>
                </div>
            </div>
            <div class="uvc-card">
                <h4>Custom Wake Word — Record Your Own (Default: "robot")</h4>
                <div class="uvc-row">
                    <input class="uvc-input" id="uvcWakeWordInput" placeholder="Wake word (default: robot)" value="robot" />
                    <button class="uvc-act primary" id="uvcWakeSetBtn">Set</button>
                    <button class="uvc-act" id="uvcWakeResetBtn" title="Reset wake word back to default 'robot'">Reset</button>
                </div>
                <div class="uvc-row">
                    <button class="uvc-act warn" id="uvcWakeRecordBtn" style="flex:1;">Record on Robot Mic (3s)</button>
                    <label class="uvc-act" style="cursor:pointer;" title="Upload a 1-3s WAV clip to enroll onto robot">
                        Enroll .wav <input type="file" id="uvcWakeUploadWav" accept=".wav,audio/wav" style="display:none;" />
                    </label>
                </div>
                <div style="font-size:11px;color:#94a3b8" id="uvcWakeFeedback">Say "robot" to wake the robot, or record your own custom wake word.</div>
                <div class="uvc-list" id="uvcWakeSamplesList" style="max-height:95px;"></div>
            </div>
            <div class="uvc-card">
                <h4>
                    Follow Me (Closest Human)
                    <span class="uvc-badge blue" id="uvcFollowBadge" style="float:right;">IDLE</span>
                </h4>
                <div style="font-size:11.5px;color:#cbd5e1" id="uvcFollowMeta">Idle · Say "robot, follow me" or click Start (target 1.20 m)</div>
                <div class="uvc-row">
                    <button class="uvc-act success" id="uvcFollowStartBtn" style="flex:1;">Start Follow Me</button>
                    <button class="uvc-act danger" id="uvcFollowStopBtn" style="flex:1;">Stop Follow</button>
                    <a class="uvc-act" href="/api/camera/stream?overlay=follow" target="_blank" style="text-decoration:none;" title="Open live camera feed with Follow Me detection overlay">Overlay</a>
                </div>
                <div class="uvc-row">
                    <label class="uvc-check" style="flex:1;">
                        Target <input type="range" id="uvcFollowDistSlider" min="0.8" max="2.5" step="0.1" value="1.2" style="width:95px;" />
                        <span id="uvcFollowDistVal">1.2m</span>
                    </label>
                    <label class="uvc-check"><input type="checkbox" id="uvcFollowBackup" /> Allow Backup</label>
                </div>
            </div>
            <div class="uvc-card">
                <h4>Supported Commands (Click to Test on Robot)</h4>
                <div class="uvc-chips" id="uvcVoiceChips"></div>
                <div class="uvc-row">
                    <input class="uvc-input" id="uvcVoiceTestInput" placeholder="Test spoken phrase (e.g. move forward 2 steps)" />
                    <button class="uvc-act primary" id="uvcVoiceTestBtn">Send</button>
                </div>
            </div>
            <div class="uvc-card">
                <h4>Live On-Robot Transcript &amp; Execution Log</h4>
                <div class="uvc-log" id="uvcVoiceLog"><span style="color:#64748b">Listening on robot...</span></div>
            </div>
        </div>
    `;
    document.body.appendChild(voicePopup);

    // ---------------- Make Popups Draggable ----------------
    function makeDraggable(popup, handle) {
        let ox = 0, oy = 0, dragging = false;
        handle.addEventListener("mousedown", (e) => {
            if (e.target.closest("button")) return;
            dragging = true;
            const rect = popup.getBoundingClientRect();
            popup.style.left = rect.left + "px";
            popup.style.top = rect.top + "px";
            popup.style.right = "auto";
            ox = e.clientX - rect.left;
            oy = e.clientY - rect.top;
        });
        window.addEventListener("mousemove", (e) => {
            if (!dragging) return;
            popup.style.left = Math.max(4, Math.min(window.innerWidth - 100, e.clientX - ox)) + "px";
            popup.style.top = Math.max(4, Math.min(window.innerHeight - 60, e.clientY - oy)) + "px";
        });
        window.addEventListener("mouseup", () => { dragging = false; });
    }
    makeDraggable(navPopup, document.getElementById("uvcNavDrag"));
    makeDraggable(voicePopup, document.getElementById("uvcVoiceDrag"));

    // ---------------- Toggle Handlers & Keyboard Shortcuts ----------------
    function togglePopup(popup, btn) {
        const show = !popup.classList.contains("visible");
        popup.classList.toggle("visible", show);
        btn.classList.toggle("active", show);
        if (show && popup === navPopup) { refreshNavStatus(); refreshCloud(); }
        if (show && popup === voicePopup) { refreshVoiceStatus(); refreshFollowStatus(); }
    }
    navBtn.addEventListener("click", () => togglePopup(navPopup, navBtn));
    voiceBtn.addEventListener("click", () => togglePopup(voicePopup, voiceBtn));
    document.getElementById("uvcNavClose").addEventListener("click", () => togglePopup(navPopup, navBtn));
    document.getElementById("uvcVoiceClose").addEventListener("click", () => togglePopup(voicePopup, voiceBtn));

    window.addEventListener("keydown", (e) => {
        if (e.target.tagName === "INPUT" || e.target.tagName === "TEXTAREA") return;
        if (e.key === "n" || e.key === "N") togglePopup(navPopup, navBtn);
        if (e.key === "v" || e.key === "V") togglePopup(voicePopup, voiceBtn);
    });

    // ---------------- Stepper Switching ----------------
    function setNavStep(step) {
        navTab = step;
        document.getElementById("uvcPaneMap").style.display = step === "map" ? "block" : "none";
        document.getElementById("uvcPaneLoc").style.display = step === "localize" ? "block" : "none";
        document.getElementById("uvcPaneMis").style.display = step === "mission" ? "block" : "none";
        document.querySelectorAll(".uvc-step").forEach((el) => {
            el.classList.toggle("current", el.dataset.step === step);
        });
        const hint = document.getElementById("uvcCanvasHint");
        if (step === "localize") hint.textContent = "Drag on map to set robot initial pose (X, Y, Yaw)";
        else if (step === "mission") hint.textContent = "Drag on map to place new Waypoint · Scroll to zoom";
        else hint.textContent = "Scroll: Zoom · Walk robot while mapping to build 3D/2D map";
    }
    document.querySelectorAll(".uvc-step").forEach((b) => {
        b.addEventListener("click", () => setNavStep(b.dataset.step));
    });

    // ---------------- Canvas 2D Map + CRUSH 3D PointCloud Renderer ----------------
    const canvas = document.getElementById("uvcMapCanvas");
    const ctx = canvas.getContext("2d");
    const map3dWrap = document.getElementById("uvcMap3dWrap");
    let viewMode = "2d"; // "2d" | "3d"
    let gridImg = null;
    let gridImgMapId = null;
    let panState = null;

    // CRUSH height-based gradient (deep blue -> cyan -> green -> yellow)
    function heightColorRGB(z, minZ, maxZ) {
        const t = Math.max(0, Math.min(1, (z - minZ) / (maxZ - minZ || 1)));
        let r, g, b;
        if (t < 0.25) {
            r = 0.12; g = 0.28 + t * 2.0; b = 0.65 + t * 1.4;
        } else if (t < 0.5) {
            const s = (t - 0.25) * 4;
            r = 0.12 + s * 0.2; g = 0.78 + s * 0.22; b = 1.0 - s * 0.5;
        } else if (t < 0.75) {
            const s = (t - 0.5) * 4;
            r = 0.32 + s * 0.5; g = 1.0; b = 0.5 - s * 0.3;
        } else {
            const s = (t - 0.75) * 4;
            r = 0.82 + s * 0.18; g = 1.0 - s * 0.3; b = 0.2;
        }
        return [r, g, b];
    }

    function heightColorCSS(z, minZ, maxZ) {
        const [r, g, b] = heightColorRGB(z, minZ, maxZ);
        return `rgb(${Math.round(r * 255)},${Math.round(g * 255)},${Math.round(b * 255)})`;
    }

    function fitMapBounds() {
        const pts = (cloudData.points && cloudData.points.length >= 3) ? cloudData.points : (cloudData.live_scan || []);
        const wps = navData.waypoints || [];
        let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
        for (let i = 0; i + 2 < pts.length; i += 3) {
            if (pts[i] < minX) minX = pts[i];
            if (pts[i] > maxX) maxX = pts[i];
            if (pts[i + 1] < minY) minY = pts[i + 1];
            if (pts[i + 1] > maxY) maxY = pts[i + 1];
        }
        wps.forEach((w) => {
            if (w.x < minX) minX = w.x; if (w.x > maxX) maxX = w.x;
            if (w.y < minY) minY = w.y; if (w.y > maxY) maxY = w.y;
        });
        if (!isFinite(minX)) {
            const pose = (navData.slam && navData.slam.pose) || { x: 0, y: 0 };
            viewCenter = { x: pose.x || 0, y: pose.y || 0 };
            viewScale = 42;
        } else {
            viewCenter = { x: (minX + maxX) * 0.5, y: (minY + maxY) * 0.5 };
            const span = Math.max(2.5, maxX - minX + 1.5, maxY - minY + 1.5);
            viewScale = Math.max(10, Math.min(140, Math.min(canvas.width, canvas.height) / span));
        }
        drawMap();
    }

    function ensureGridImage() {
        const slam = navData.slam || {};
        const mid = slam.active_map_id;
        if (!mid) { gridImg = null; gridImgMapId = null; return; }
        if (mid === gridImgMapId && gridImg) return;
        gridImgMapId = mid;
        const img = new Image();
        img.onload = () => { gridImg = img; drawMap(); };
        img.onerror = () => { gridImg = null; };
        img.src = `/api/nav/map_grid.png?t=${Date.now()}`;
    }

    // --- CRUSH-inspired 3D Three.js Viewer inside Navigation Panel ---
    let t3 = null;
    function ensure3DViewer() {
        if (t3 || typeof THREE === "undefined") return;
        const w = map3dWrap.clientWidth || 460;
        const h = map3dWrap.clientHeight || 480;
        const scene = new THREE.Scene();
        scene.background = new THREE.Color(0x050811);
        const camera = new THREE.PerspectiveCamera(55, w / h, 0.1, 200);
        camera.position.set(0, 8, 8);
        const renderer = new THREE.WebGLRenderer({ antialias: true });
        renderer.setSize(w, h);
        renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
        map3dWrap.innerHTML = "";
        map3dWrap.appendChild(renderer.domElement);
        const controls = (THREE.OrbitControls) ? new THREE.OrbitControls(camera, renderer.domElement) : null;
        if (controls) { controls.enableDamping = true; controls.dampingFactor = 0.08; }
        scene.add(new THREE.GridHelper(30, 30, 0x1e293b, 0x0f172a));
        scene.add(new THREE.AxesHelper(1.5));

        const robotGeo = new THREE.ConeGeometry(0.22, 0.55, 8);
        robotGeo.rotateZ(-Math.PI / 2);
        const robotMesh = new THREE.Mesh(robotGeo, new THREE.MeshBasicMaterial({ color: 0x38bdf8 }));
        scene.add(robotMesh);

        const wpGroup = new THREE.Group();
        scene.add(wpGroup);

        t3 = { scene, camera, renderer, controls, mapMesh: null, scanMesh: null, pathLine: null, robotMesh, wpGroup };
        function anim3d() {
            requestAnimationFrame(anim3d);
            if (viewMode !== "3d" || !navPopup.classList.contains("visible")) return;
            if (controls) controls.update();
            renderer.render(scene, camera);
        }
        anim3d();
    }

    function update3DScene() {
        if (viewMode !== "3d") return;
        ensure3DViewer();
        if (!t3) return;
        const { scene, robotMesh, wpGroup } = t3;

        function makePoints(flat, colorMode, ptSize) {
            if (!flat || flat.length < 3) return null;
            const n = Math.floor(flat.length / 3);
            const pos = new Float32Array(n * 3);
            const cols = new Float32Array(n * 3);
            let minZ = Infinity, maxZ = -Infinity;
            for (let i = 0; i < n; i++) {
                const z = flat[i * 3 + 2];
                if (z < minZ) minZ = z;
                if (z > maxZ) maxZ = z;
            }
            for (let i = 0; i < n; i++) {
                // ROS (x fwd, y left, z up) -> Three.js (x right, y up, z back)
                pos[i * 3] = flat[i * 3];
                pos[i * 3 + 1] = flat[i * 3 + 2];
                pos[i * 3 + 2] = -flat[i * 3 + 1];
                if (colorMode === "height") {
                    const [r, g, b] = heightColorRGB(flat[i * 3 + 2], minZ, maxZ);
                    cols[i * 3] = r; cols[i * 3 + 1] = g; cols[i * 3 + 2] = b;
                } else {
                    cols[i * 3] = 0.13; cols[i * 3 + 1] = 0.83; cols[i * 3 + 2] = 0.93;
                }
            }
            const geo = new THREE.BufferGeometry();
            geo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
            geo.setAttribute("color", new THREE.BufferAttribute(cols, 3));
            return new THREE.Points(geo, new THREE.PointsMaterial({ size: ptSize, vertexColors: true, transparent: true, opacity: 0.9 }));
        }

        if (t3.mapMesh) { scene.remove(t3.mapMesh); t3.mapMesh.geometry.dispose(); t3.mapMesh.material.dispose(); t3.mapMesh = null; }
        t3.mapMesh = makePoints(cloudData.points, "height", 0.09);
        if (t3.mapMesh) scene.add(t3.mapMesh);

        if (t3.scanMesh) { scene.remove(t3.scanMesh); t3.scanMesh.geometry.dispose(); t3.scanMesh.material.dispose(); t3.scanMesh = null; }
        t3.scanMesh = makePoints(cloudData.live_scan, "cyan", 0.11);
        if (t3.scanMesh) scene.add(t3.scanMesh);

        // Path line
        if (t3.pathLine) { scene.remove(t3.pathLine); t3.pathLine.geometry.dispose(); t3.pathLine = null; }
        const path = (navData.mission && navData.mission.path) || [];
        if (path.length >= 2) {
            const pVerts = [];
            path.forEach((pt) => pVerts.push(new THREE.Vector3(pt[0], 0.15, -pt[1])));
            const pGeo = new THREE.BufferGeometry().setFromPoints(pVerts);
            t3.pathLine = new THREE.Line(pGeo, new THREE.LineBasicMaterial({ color: 0x4ade80 }));
            scene.add(t3.pathLine);
        }

        // Waypoints
        while (wpGroup.children.length > 0) wpGroup.remove(wpGroup.children[0]);
        (navData.waypoints || []).forEach((wp) => {
            const cyl = new THREE.Mesh(
                new THREE.CylinderGeometry(0.14, 0.14, 0.8, 12),
                new THREE.MeshBasicMaterial({ color: 0xf59e0b })
            );
            cyl.position.set(wp.x, 0.4, -wp.y);
            wpGroup.add(cyl);
        });

        const pose = (navData.slam && navData.slam.pose) || cloudData.pose || { x: 0, y: 0, yaw: 0 };
        robotMesh.position.set(pose.x || 0, 0.3, -(pose.y || 0));
        robotMesh.rotation.y = pose.yaw || 0;
    }

    document.getElementById("uvcView2dBtn").addEventListener("click", () => {
        viewMode = "2d";
        canvas.style.display = "block";
        map3dWrap.style.display = "none";
        document.getElementById("uvcView2dBtn").classList.add("primary");
        document.getElementById("uvcView3dBtn").classList.remove("primary");
        drawMap();
    });
    document.getElementById("uvcView3dBtn").addEventListener("click", () => {
        viewMode = "3d";
        canvas.style.display = "none";
        map3dWrap.style.display = "block";
        document.getElementById("uvcView3dBtn").classList.add("primary");
        document.getElementById("uvcView2dBtn").classList.remove("primary");
        update3DScene();
    });
    document.getElementById("uvcFitMapBtn").addEventListener("click", fitMapBounds);
    document.getElementById("uvcCenterRobotBtn").addEventListener("click", () => {
        const pose = (navData.slam && navData.slam.pose) || { x: 0, y: 0 };
        viewCenter = { x: pose.x || 0, y: pose.y || 0 };
        drawMap();
    });

    function worldToScreen(wx, wy) {
        return {
            sx: canvas.width * 0.5 + (wx - viewCenter.x) * viewScale,
            sy: canvas.height * 0.5 - (wy - viewCenter.y) * viewScale,
        };
    }
    function screenToWorld(sx, sy) {
        return {
            wx: viewCenter.x + (sx - canvas.width * 0.5) / viewScale,
            wy: viewCenter.y - (sy - canvas.height * 0.5) / viewScale,
        };
    }

    canvas.addEventListener("contextmenu", (e) => e.preventDefault());
    canvas.addEventListener("wheel", (e) => {
        e.preventDefault();
        const factor = e.deltaY < 0 ? 1.15 : 0.87;
        viewScale = Math.max(8, Math.min(200, viewScale * factor));
        drawMap();
    });

    canvas.addEventListener("mousedown", (e) => {
        if (e.button === 2 || navTab === "map") {
            panState = { x: e.clientX, y: e.clientY, cx: viewCenter.x, cy: viewCenter.y };
            return;
        }
        if (navTab !== "localize" && navTab !== "mission") return;
        const r = canvas.getBoundingClientRect();
        const sx = (e.clientX - r.left) * (canvas.width / r.width);
        const sy = (e.clientY - r.top) * (canvas.height / r.height);
        const w = screenToWorld(sx, sy);
        dragPose = { x0: w.wx, y0: w.wy, x1: w.wx, y1: w.wy };
        drawMap();
    });
    canvas.addEventListener("mousemove", (e) => {
        if (panState) {
            const r = canvas.getBoundingClientRect();
            const dx = (e.clientX - panState.x) * (canvas.width / r.width);
            const dy = (e.clientY - panState.y) * (canvas.height / r.height);
            viewCenter.x = panState.cx - dx / viewScale;
            viewCenter.y = panState.cy + dy / viewScale;
            drawMap();
            return;
        }
        if (!dragPose) return;
        const r = canvas.getBoundingClientRect();
        const sx = (e.clientX - r.left) * (canvas.width / r.width);
        const sy = (e.clientY - r.top) * (canvas.height / r.height);
        const w = screenToWorld(sx, sy);
        dragPose.x1 = w.wx;
        dragPose.y1 = w.wy;
        drawMap();
    });
    window.addEventListener("mouseup", async () => {
        if (panState) { panState = null; return; }
        if (!dragPose) return;
        const d = dragPose;
        dragPose = null;
        const yaw = Math.hypot(d.x1 - d.x0, d.y1 - d.y0) > 0.08 ? Math.atan2(d.y1 - d.y0, d.x1 - d.x0) : 0.0;
        if (navTab === "localize") {
            document.getElementById("uvcLocX").value = d.x0.toFixed(2);
            document.getElementById("uvcLocY").value = d.y0.toFixed(2);
            document.getElementById("uvcLocYaw").value = (yaw * 180 / Math.PI).toFixed(0);
            await postJson("/api/nav/localize/initial_pose", { x: d.x0, y: d.y0, yaw });
            await refreshNavStatus();
        } else if (navTab === "mission") {
            await postJson("/api/nav/waypoints", { x: d.x0, y: d.y0, yaw });
            await refreshNavStatus();
        }
        drawMap();
    });

    function drawArrow(wx, wy, yaw, color, label, radius = 9) {
        const p = worldToScreen(wx, wy);
        ctx.save();
        ctx.translate(p.sx, p.sy);
        ctx.rotate(-yaw);
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(0, 0, radius, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = "#fff";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(radius + 9, 0);
        ctx.stroke();
        ctx.restore();
        if (label) {
            ctx.fillStyle = "#f8fafc";
            ctx.font = "bold 11px sans-serif";
            ctx.fillText(label, p.sx + 10, p.sy - 8);
        }
    }

    function drawMap() {
        if (viewMode === "3d") { update3DScene(); return; }
        ensureGridImage();
        ctx.fillStyle = "#050811";
        ctx.fillRect(0, 0, canvas.width, canvas.height);

        // 1m grid
        ctx.strokeStyle = "rgba(148,163,184,0.10)";
        ctx.lineWidth = 1;
        const step = viewScale;
        const ox = (canvas.width * 0.5 - viewCenter.x * viewScale) % step;
        const oy = (canvas.height * 0.5 + viewCenter.y * viewScale) % step;
        for (let x = ox; x < canvas.width; x += step) {
            ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, canvas.height); ctx.stroke();
        }
        for (let y = oy; y < canvas.height; y += step) {
            ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(canvas.width, y); ctx.stroke();
        }

        // 2D occupancy grid floorplan overlay
        const mapMeta = (navData.slam && navData.slam.map_meta) || null;
        if (gridImg && mapMeta && mapMeta.origin && mapMeta.resolution && mapMeta.width && mapMeta.height) {
            const wMeters = mapMeta.width * mapMeta.resolution;
            const hMeters = mapMeta.height * mapMeta.resolution;
            const topLeft = worldToScreen(mapMeta.origin[0], mapMeta.origin[1] + hMeters);
            ctx.imageSmoothingEnabled = false;
            ctx.drawImage(gridImg, topLeft.sx, topLeft.sy, wMeters * viewScale, hMeters * viewScale);
        }

        // Saved / mapping point cloud (CRUSH height-colored gradient)
        const pts = cloudData.points || [];
        if (pts.length >= 3) {
            let minZ = 0.0, maxZ = 2.0;
            for (let i = 0; i + 2 < pts.length; i += 3) {
                const z = pts[i + 2];
                if (z < minZ) minZ = z;
                if (z > maxZ) maxZ = z;
            }
            for (let i = 0; i + 2 < pts.length; i += 3) {
                const p = worldToScreen(pts[i], pts[i + 1]);
                ctx.fillStyle = heightColorCSS(pts[i + 2], minZ, maxZ);
                ctx.fillRect(p.sx, p.sy, 2.2, 2.2);
            }
        }

        // Live LiDAR scan in bright cyan
        const scan = cloudData.live_scan || [];
        ctx.fillStyle = "#22d3ee";
        for (let i = 0; i + 2 < scan.length; i += 3) {
            const p = worldToScreen(scan[i], scan[i + 1]);
            ctx.fillRect(p.sx, p.sy, 2.5, 2.5);
        }

        // Planned global path
        const path = (navData.mission && navData.mission.path) || [];
        if (path.length >= 2) {
            ctx.strokeStyle = "#4ade80";
            ctx.lineWidth = 2.5;
            ctx.beginPath();
            path.forEach((pt, idx) => {
                const p = worldToScreen(pt[0], pt[1]);
                if (idx === 0) ctx.moveTo(p.sx, p.sy);
                else ctx.lineTo(p.sx, p.sy);
            });
            ctx.stroke();
        }

        // Waypoints
        (navData.waypoints || []).forEach((wp) => {
            drawArrow(wp.x, wp.y, wp.yaw || 0, "#f59e0b", `WP ${wp.index}`);
        });

        // Robot pose
        const pose = (navData.slam && navData.slam.pose) || cloudData.pose || { x: 0, y: 0, yaw: 0 };
        drawArrow(pose.x, pose.y, pose.yaw || 0, "#38bdf8", "Robot", 10);

        // Drag preview
        if (dragPose) {
            const yaw = Math.atan2(dragPose.y1 - dragPose.y0, dragPose.x1 - dragPose.x0);
            drawArrow(dragPose.x0, dragPose.y0, yaw, "#a855f7", navTab === "localize" ? "Init" : "New WP", 9);
        }
    }

    // ---------------- API Helpers ----------------
    async function postJson(url, body) {
        const res = await fetch(url, {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(body || {}),
        });
        return res.json();
    }

    let selectedMissionId = null;

    function renderNavUI() {
        const slam = navData.slam || {};
        const mis = navData.mission || {};

        const stateBadge = document.getElementById("uvcNavStateBadge");
        stateBadge.textContent = mis.state || "IDLE";
        stateBadge.className = "uvc-badge " + (
            mis.state === "RUNNING" ? "green" :
            mis.state === "WAITING_OBSTACLE" || mis.state === "PAUSED" ? "amber" : "blue"
        );

        const obsBadge = document.getElementById("uvcNavObsBadge");
        const zone = (mis.obstacle_zone || "clear").toUpperCase();
        const distTxt = mis.min_obstacle_dist != null ? ` ${mis.min_obstacle_dist}m` : "";
        obsBadge.textContent = `OBS: ${zone}${distTxt}`;
        obsBadge.className = "uvc-badge " + (zone === "BLOCKED" ? "red" : zone === "CAUTION" ? "amber" : "green");

        const dotClass = "uvc-dot " + (mis.state === "RUNNING" ? "ok" : slam.localized ? "ok" : slam.mode === "mapping" ? "warn" : "");
        document.getElementById("uvcNavDot").className = dotClass;
        document.getElementById("uvcNavHdrDot").className = dotClass;

        document.getElementById("uvcStepMap").classList.toggle("done", Boolean(slam.active_map_id));
        document.getElementById("uvcStepLoc").classList.toggle("done", Boolean(slam.localized));

        const pose = slam.pose || { x: 0, y: 0, yaw_deg: 0 };
        document.getElementById("uvcPoseReadout").textContent =
            `Pose: (${Number(pose.x || 0).toFixed(2)}, ${Number(pose.y || 0).toFixed(2)}, ${Number(pose.yaw_deg || 0).toFixed(0)}°)`;

        const lidar = slam.lidar || {};
        document.getElementById("uvcMapStats").textContent =
            `Mode: ${slam.mode || "idle"} · LiDAR: ${lidar.source || "waiting"} · Points: ${slam.mapping_point_count || 0}`;
        document.getElementById("uvcLocStatus").textContent =
            slam.localized
                ? `Localized on '${slam.active_map_name}' (fitness ${slam.localization_fitness})`
                : `Not localized${slam.active_map_name ? ` (loaded: ${slam.active_map_name})` : ""}`;
        document.getElementById("uvcMissionMsg").textContent =
            `${mis.message || "Idle"}${mis.repeat ? ` · Lap ${mis.lap || 1} (Repeat ON)` : ""}`;

        // Maps list
        const mapsEl = document.getElementById("uvcMapsList");
        mapsEl.innerHTML = (navData.maps || []).length === 0
            ? `<div style="color:#64748b;font-size:11px;">No saved maps yet. Start Mapping or Import .zip.</div>`
            : (navData.maps || []).map((m) => `
                <div class="uvc-item">
                    <div>
                        <strong>${m.name}</strong>
                        ${slam.active_map_id === m.id ? `<span class="uvc-badge green">ACTIVE</span>` : ""}
                        <div style="color:#94a3b8;font-size:10px;">${m.point_count || 0} pts · ${m.waypoint_count || 0} WPs</div>
                    </div>
                    <div class="uvc-row">
                        <button class="uvc-act primary" data-load-map="${m.id}">Load</button>
                        <a class="uvc-act" href="/api/nav/maps/${m.id}/export" style="text-decoration:none;">Zip</a>
                        <button class="uvc-act danger" data-del-map="${m.id}">×</button>
                    </div>
                </div>
            `).join("");

        mapsEl.querySelectorAll("[data-load-map]").forEach((btn) => {
            btn.addEventListener("click", async () => {
                await postJson(`/api/nav/maps/${btn.dataset.loadMap}/load`);
                await refreshNavStatus();
                await refreshCloud();
                setNavStep("localize");
            });
        });
        mapsEl.querySelectorAll("[data-del-map]").forEach((btn) => {
            btn.addEventListener("click", async () => {
                await fetch(`/api/nav/maps/${btn.dataset.delMap}`, { method: "DELETE" });
                await refreshNavStatus();
            });
        });

        // Waypoints list
        const wpEl = document.getElementById("uvcWpList");
        wpEl.innerHTML = (navData.waypoints || []).length === 0
            ? `<div style="color:#64748b;font-size:11px;">No waypoints on active map.</div>`
            : (navData.waypoints || []).map((w) => `
                <div class="uvc-item">
                    <label class="uvc-check">
                        <input type="checkbox" class="uvc-wp-sel" value="${w.id}" checked />
                        <span><strong>#${w.index} ${w.name}</strong> (${w.x.toFixed(2)}, ${w.y.toFixed(2)})</span>
                    </label>
                    <div class="uvc-row">
                        <button class="uvc-act success" data-goto-wp="${w.id}">Go To</button>
                        <button class="uvc-act danger" data-del-wp="${w.id}">×</button>
                    </div>
                </div>
            `).join("");

        wpEl.querySelectorAll("[data-goto-wp]").forEach((btn) => {
            btn.addEventListener("click", async () => {
                await postJson("/api/nav/goto_waypoint", { wp_id: btn.dataset.gotoWp });
                await refreshNavStatus();
            });
        });
        wpEl.querySelectorAll("[data-del-wp]").forEach((btn) => {
            btn.addEventListener("click", async () => {
                await fetch(`/api/nav/waypoints/${btn.dataset.delWp}`, { method: "DELETE" });
                await refreshNavStatus();
            });
        });

        // Missions list
        const misEl = document.getElementById("uvcMissionList");
        const missions = navData.missions || [];
        if (!selectedMissionId && missions.length > 0) selectedMissionId = missions[0].id;
        misEl.innerHTML = missions.length === 0
            ? `<div style="color:#64748b;font-size:11px;">Select waypoints above and click Save Mission.</div>`
            : missions.map((m) => `
                <div class="uvc-item" style="${selectedMissionId === m.id ? "border-color:#38bdf8;" : ""}">
                    <label class="uvc-check">
                        <input type="radio" name="uvcMissionPick" value="${m.id}" ${selectedMissionId === m.id ? "checked" : ""} />
                        <span><strong>${m.name}</strong> (${(m.waypoint_ids || []).length} WPs${m.repeat ? " · Repeat" : ""})</span>
                    </label>
                    <button class="uvc-act danger" data-del-mis="${m.id}">×</button>
                </div>
            `).join("");
        misEl.querySelectorAll("input[name=uvcMissionPick]").forEach((r) => {
            r.addEventListener("change", () => { selectedMissionId = r.value; });
        });
        misEl.querySelectorAll("[data-del-mis]").forEach((btn) => {
            btn.addEventListener("click", async () => {
                await fetch(`/api/nav/missions/${btn.dataset.delMis}`, { method: "DELETE" });
                if (selectedMissionId === btn.dataset.delMis) selectedMissionId = null;
                await refreshNavStatus();
            });
        });

        drawMap();
    }

    async function refreshNavStatus() {
        try {
            const res = await fetch("/api/nav/status");
            navData = await res.json();
            renderNavUI();
        } catch (_) {}
    }

    async function refreshCloud() {
        try {
            const res = await fetch("/api/nav/cloud");
            cloudData = await res.json();
            drawMap();
        } catch (_) {}
    }

    // Navigation button actions
    document.getElementById("uvcStartMapBtn").addEventListener("click", async () => {
        await postJson("/api/nav/mapping/start");
        await refreshNavStatus();
    });
    document.getElementById("uvcStopSaveMapBtn").addEventListener("click", async () => {
        const name = document.getElementById("uvcMapNameInput").value.trim() || `Map ${new Date().toLocaleTimeString()}`;
        await postJson("/api/nav/mapping/stop", { name });
        document.getElementById("uvcMapNameInput").value = "";
        await refreshNavStatus();
        await refreshCloud();
    });
    document.getElementById("uvcImportZip").addEventListener("change", async (e) => {
        const f = e.target.files && e.target.files[0];
        if (!f) return;
        const fd = new FormData();
        fd.append("file", f);
        await fetch("/api/nav/maps/import", { method: "POST", body: fd });
        e.target.value = "";
        await refreshNavStatus();
    });
    document.getElementById("uvcSetPoseBtn").addEventListener("click", async () => {
        const x = parseFloat(document.getElementById("uvcLocX").value || "0");
        const y = parseFloat(document.getElementById("uvcLocY").value || "0");
        const yaw = parseFloat(document.getElementById("uvcLocYaw").value || "0") * Math.PI / 180;
        await postJson("/api/nav/localize/initial_pose", { x, y, yaw });
        await refreshNavStatus();
    });
    document.getElementById("uvcStopLocBtn").addEventListener("click", async () => {
        await postJson("/api/nav/localize/stop");
        await refreshNavStatus();
    });
    document.getElementById("uvcDropWpBtn").addEventListener("click", async () => {
        await postJson("/api/nav/waypoints/drop_here", {});
        await refreshNavStatus();
    });
    document.getElementById("uvcSaveMissionBtn").addEventListener("click", async () => {
        const wpIds = Array.from(document.querySelectorAll(".uvc-wp-sel:checked")).map((c) => c.value);
        const name = document.getElementById("uvcMissionName").value.trim() || "Patrol Mission";
        const repeat = document.getElementById("uvcMissionRepeat").checked;
        const obstacle_avoidance = document.getElementById("uvcMissionAvoid").checked;
        const max_linear_speed = parseFloat(document.getElementById("uvcMissionSpeed").value || "0.45");
        const r = await postJson("/api/nav/missions", {
            name, waypoint_ids: wpIds, repeat, obstacle_avoidance, max_linear_speed
        });
        if (r && r.mission) selectedMissionId = r.mission.id;
        await refreshNavStatus();
    });
    document.getElementById("uvcRunMissionBtn").addEventListener("click", async () => {
        const repeat = document.getElementById("uvcMissionRepeat").checked;
        await postJson("/api/nav/mission/run", { mission_id: selectedMissionId, repeat });
        await refreshNavStatus();
    });
    document.getElementById("uvcPauseMissionBtn").addEventListener("click", async () => {
        await postJson("/api/nav/mission/pause");
        await refreshNavStatus();
    });
    document.getElementById("uvcContinueMissionBtn").addEventListener("click", async () => {
        await postJson("/api/nav/mission/continue");
        await refreshNavStatus();
    });
    document.getElementById("uvcStopMissionBtn").addEventListener("click", async () => {
        await postJson("/api/nav/mission/stop");
        await refreshNavStatus();
    });

    // ---------------- Voice UI ----------------
    const SAMPLE_VOICE_COMMANDS = [
        "stop", "follow me", "stop following", "move forward 2 steps", "move back", "turn left", "turn right",
        "start mission", "pause mission", "continue mission",
        "place waypoint", "go to waypoint 1", "say hello", "get up", "lie down"
    ];
    const chipsEl = document.getElementById("uvcVoiceChips");
    chipsEl.innerHTML = SAMPLE_VOICE_COMMANDS.map((c) => `<span class="uvc-chip">${c}</span>`).join("");
    chipsEl.querySelectorAll(".uvc-chip").forEach((ch) => {
        ch.addEventListener("click", () => {
            document.getElementById("uvcVoiceTestInput").value = ch.textContent;
        });
    });

    function renderVoiceUI(st) {
        if (!st) return;
        voiceData = st;
        const asr = st.asr || {};
        const aud = st.audio || {};
        const badge = document.getElementById("uvcVoiceStateBadge");
        const stateTxt = st.muted ? "MUTED" : (asr.awake ? "LISTENING" : (asr.ready ? "READY" : "INIT"));
        badge.textContent = stateTxt;
        badge.className = "uvc-badge " + (st.muted ? "red" : asr.awake ? "green" : asr.ready ? "blue" : "amber");

        const dotClass = "uvc-dot " + (st.muted ? "err" : asr.ready ? "ok" : "warn");
        document.getElementById("uvcVoiceDot").className = dotClass;
        document.getElementById("uvcVoiceHdrDot").className = dotClass;

        document.getElementById("uvcVoiceMeta").textContent =
            `Mic: ${aud.active_source || "idle"} (${aud.audio_live ? "LIVE" : "no packets"}) · ASR: ${asr.ready ? "sherpa-onnx OK" : (asr.error || "loading")} · TTS: ${(st.feedback || {}).tts_backend || "none"}`;
        const warnEl = document.getElementById("uvcVoiceMicWarn");
        if (warnEl) {
            if (!aud.audio_live) {
                warnEl.style.display = "block";
                warnEl.textContent = "No live microphone packets detected on G1 multicast (239.168.123.161:5555) or USB mic. Enable robot Voice Mode (R1+R2+Y) or connect a USB mic to PC2.";
            } else {
                warnEl.style.display = "none";
            }
        }
        const pct = Math.min(100, Math.round((aud.rms_level || 0) * 600));
        document.getElementById("uvcVoiceMeter").style.width = pct + "%";

        const primaryWw = asr.primary_wake_word || "robot";
        const wwLbl = document.getElementById("uvcVoiceWakeLabel");
        if (wwLbl) wwLbl.textContent = `"${primaryWw}"`;
        const wwInp = document.getElementById("uvcWakeWordInput");
        if (wwInp && document.activeElement !== wwInp) wwInp.value = primaryWw;

        const samples = (asr.wake_word_store && asr.wake_word_store.recorded_samples) || [];
        const samplesEl = document.getElementById("uvcWakeSamplesList");
        if (samplesEl) {
            samplesEl.innerHTML = samples.length === 0
                ? `<div style="color:#64748b;font-size:10.5px;">No recorded voice samples yet (using text wake word "${primaryWw}").</div>`
                : samples.map((s) => `
                    <div class="uvc-item">
                        <span><strong>${s.label}</strong> (${s.duration_sec}s${s.asr_transcript ? ` · heard "${s.asr_transcript}"` : ""})</span>
                        <button class="uvc-act danger" data-del-ww="${s.id}">×</button>
                    </div>
                `).join("");
            samplesEl.querySelectorAll("[data-del-ww]").forEach((btn) => {
                btn.addEventListener("click", async () => {
                    const res = await fetch(`/api/voice/wake_word/samples/${btn.dataset.delWw}`, { method: "DELETE" });
                    const d = await res.json();
                    if (d && d.status) renderVoiceUI(d.status);
                });
            });
        }

        document.getElementById("uvcVoiceMute").checked = Boolean(st.muted);
        document.getElementById("uvcVoiceWake").checked = Boolean(asr.wake_word_enabled);
        document.getElementById("uvcVoiceConfirmLie").checked = Boolean(st.confirm_lie_down);
        document.getElementById("uvcVoiceAutoWalk").checked = Boolean(st.auto_enter_walk);
        if (st.step_length_m) document.getElementById("uvcVoiceStep").value = st.step_length_m;
        if (st.default_turn_deg) document.getElementById("uvcVoiceTurn").value = st.default_turn_deg;

        const hist = st.history || [];
        const logEl = document.getElementById("uvcVoiceLog");
        logEl.innerHTML = hist.length === 0
            ? `<span style="color:#64748b">Listening on robot PC2...</span>`
            : hist.slice(0, 15).map((h) => {
                const t = new Date((h.ts || 0) * 1000).toLocaleTimeString();
                const col = h.ok ? "#86efac" : "#fca5a5";
                return `<div><span style="color:#64748b">[${t}]</span> <span style="color:${col}">${h.type}</span> ${h.text ? `"${h.text}" → ` : ""}${h.message || ""}</div>`;
            }).join("");
    }

    async function refreshVoiceStatus() {
        try {
            const res = await fetch("/api/voice/status");
            renderVoiceUI(await res.json());
        } catch (_) {}
    }

    document.getElementById("uvcVoiceApplyBtn").addEventListener("click", async () => {
        const res = await postJson("/api/voice/config", {
            muted: document.getElementById("uvcVoiceMute").checked,
            wake_word_enabled: document.getElementById("uvcVoiceWake").checked,
            confirm_lie_down: document.getElementById("uvcVoiceConfirmLie").checked,
            auto_enter_walk: document.getElementById("uvcVoiceAutoWalk").checked,
            step_length_m: parseFloat(document.getElementById("uvcVoiceStep").value || "0.35"),
            default_turn_deg: parseFloat(document.getElementById("uvcVoiceTurn").value || "90"),
        });
        if (res && res.status) renderVoiceUI(res.status);
    });

    document.getElementById("uvcVoiceTestBtn").addEventListener("click", async () => {
        const input = document.getElementById("uvcVoiceTestInput");
        const text = input.value.trim();
        if (!text) return;
        await postJson("/api/voice/test_command", { text });
        input.value = "";
        await refreshVoiceStatus();
        await refreshFollowStatus();
        await refreshNavStatus();
    });
    document.getElementById("uvcVoiceTestInput").addEventListener("keydown", (e) => {
        if (e.key === "Enter") document.getElementById("uvcVoiceTestBtn").click();
    });

    // Custom "Record Your Own" Wake Word controls
    document.getElementById("uvcWakeSetBtn").addEventListener("click", async () => {
        const phrase = document.getElementById("uvcWakeWordInput").value.trim();
        const fb = document.getElementById("uvcWakeFeedback");
        if (!phrase) return;
        fb.textContent = `Updating wake word to "${phrase}"...`;
        const res = await postJson("/api/voice/wake_word/set", { wake_word: phrase });
        fb.textContent = res.ok ? `Wake word set to "${res.wake_word.primary_wake_word}".` : `Error: ${res.error}`;
        if (res.status) renderVoiceUI(res.status);
    });

    document.getElementById("uvcWakeResetBtn").addEventListener("click", async () => {
        const fb = document.getElementById("uvcWakeFeedback");
        const res = await postJson("/api/voice/wake_word/reset", {});
        fb.textContent = res.ok ? `Reset wake word to default "robot".` : `Error: ${res.error}`;
        if (res.status) renderVoiceUI(res.status);
    });

    document.getElementById("uvcWakeRecordBtn").addEventListener("click", async () => {
        const btn = document.getElementById("uvcWakeRecordBtn");
        const fb = document.getElementById("uvcWakeFeedback");
        const label = document.getElementById("uvcWakeWordInput").value.trim() || null;
        btn.disabled = true;
        let left = 3;
        fb.textContent = `Recording on robot mic... Speak your wake word clearly (${left}s)`;
        const timer = setInterval(() => {
            left -= 1;
            if (left > 0) fb.textContent = `Recording on robot mic... Speak now (${left}s)`;
            else fb.textContent = `Processing & saving wake word on robot...`;
        }, 1000);
        try {
            const res = await postJson("/api/voice/wake_word/record", { label, duration_sec: 3.0 });
            if (res.ok) {
                fb.textContent = `Saved custom wake word "${res.sample.label}" (${res.sample.duration_sec}s)!`;
                if (res.status) renderVoiceUI(res.status);
            } else {
                fb.textContent = `Recording failed: ${res.error}`;
            }
        } catch (err) {
            fb.textContent = `Recording error: ${err.message}`;
        } finally {
            clearInterval(timer);
            btn.disabled = false;
        }
    });

    document.getElementById("uvcWakeUploadWav").addEventListener("change", async (e) => {
        const f = e.target.files && e.target.files[0];
        if (!f) return;
        const fb = document.getElementById("uvcWakeFeedback");
        const label = document.getElementById("uvcWakeWordInput").value.trim() || "";
        const fd = new FormData();
        fd.append("file", f);
        if (label) fd.append("label", label);
        fb.textContent = `Enrolling "${f.name}" on robot...`;
        try {
            const r = await fetch("/api/voice/wake_word/upload", { method: "POST", body: fd });
            const res = await r.json();
            fb.textContent = res.ok
                ? `Enrolled custom wake word "${res.sample.label}" (${res.sample.duration_sec}s)!`
                : `Upload error: ${res.error}`;
            if (res.status) renderVoiceUI(res.status);
        } catch (err) {
            fb.textContent = `Upload failed: ${err.message}`;
        }
        e.target.value = "";
    });

    // ---------------- Follow Me UI ----------------
    function renderFollowUI(st) {
        if (!st) return;
        const badge = document.getElementById("uvcFollowBadge");
        const meta = document.getElementById("uvcFollowMeta");
        if (!badge || !meta) return;
        const s = (st.state || "idle").toUpperCase();
        badge.textContent = s;
        badge.className = "uvc-badge " + (
            s === "FOLLOWING" || s === "HOLDING" ? "green" :
            s === "BLOCKED" || s === "LOST_PAUSED" ? "red" :
            s === "ACQUIRING" || s === "SEARCHING" ? "amber" : "blue"
        );

        const cfg = st.config || {};
        const goal = Number(cfg.target_distance_m || 1.2).toFixed(2);
        const slider = document.getElementById("uvcFollowDistSlider");
        const valEl = document.getElementById("uvcFollowDistVal");
        if (slider && document.activeElement !== slider && cfg.target_distance_m) {
            slider.value = cfg.target_distance_m;
            if (valEl) valEl.textContent = `${Number(cfg.target_distance_m).toFixed(1)}m`;
        }
        const bkEl = document.getElementById("uvcFollowBackup");
        if (bkEl && typeof cfg.allow_backup === "boolean") bkEl.checked = cfg.allow_backup;

        if (!st.active) {
            meta.textContent = st.error
                ? `Idle (${st.error})`
                : `Idle · Say "robot, follow me" or click Start (target ${goal} m)`;
        } else if (st.target) {
            const t = st.target;
            meta.textContent =
                `Target: ${Number(t.distance_m).toFixed(2)}m (${t.bearing_deg >= 0 ? "+" : ""}${t.bearing_deg}°) · ` +
                `${st.humans_in_view || 0} human(s) · ${t.distance_source} · ${st.detector_fps || 0} FPS · obs=${st.obstacle_zone}`;
        } else {
            meta.textContent = `State: ${s} · ${st.humans_in_view || 0} human(s) in FoV · ${st.detector_fps || 0} FPS`;
        }
    }

    async function refreshFollowStatus() {
        try {
            const res = await fetch("/api/follow/status");
            if (res.ok) renderFollowUI(await res.json());
        } catch (_) {}
    }

    document.getElementById("uvcFollowStartBtn").addEventListener("click", async () => {
        const d = parseFloat(document.getElementById("uvcFollowDistSlider").value || "1.2");
        const r = await postJson("/api/follow/start", { target_distance_m: d });
        if (r && r.status) renderFollowUI(r.status);
        if (r && !r.ok && r.message) {
            document.getElementById("uvcFollowMeta").textContent = `Cannot start: ${r.message}`;
        }
    });
    document.getElementById("uvcFollowStopBtn").addEventListener("click", async () => {
        const r = await postJson("/api/follow/stop", {});
        if (r && r.status) renderFollowUI(r.status);
    });
    document.getElementById("uvcFollowDistSlider").addEventListener("input", (e) => {
        document.getElementById("uvcFollowDistVal").textContent = `${parseFloat(e.target.value).toFixed(1)}m`;
    });
    document.getElementById("uvcFollowDistSlider").addEventListener("change", async (e) => {
        const r = await postJson("/api/follow/config", { target_distance_m: parseFloat(e.target.value) });
        if (r && r.status) renderFollowUI(r.status);
    });
    document.getElementById("uvcFollowBackup").addEventListener("change", async (e) => {
        const r = await postJson("/api/follow/config", { allow_backup: e.target.checked });
        if (r && r.status) renderFollowUI(r.status);
    });

    // ---------------- Dynamic Robot Profile & SocketIO Hooks ----------------
    fetch("/api/robot/profile")
        .then((r) => r.json())
        .then((p) => {
            if (p && p.display_name) {
                const h1 = document.querySelector("#mainHeader h1");
                if (h1) h1.textContent = `${p.display_name} Web Controller`;
                document.title = `${p.display_name} Web Controller`;
            }
        })
        .catch(() => {});

    // Attach to existing page SocketIO client if present, plus light polling while open
    if (typeof window.socket !== "undefined" && window.socket && window.socket.on) {
        window.socket.on("nav_state", (st) => { navData.mission = st; renderNavUI(); });
        window.socket.on("voice_status", (st) => renderVoiceUI(st));
        window.socket.on("follow_status", (st) => renderFollowUI(st));
    }
    refreshNavStatus();
    refreshVoiceStatus();
    refreshFollowStatus();
    setInterval(() => {
        if (navPopup.classList.contains("visible")) { refreshNavStatus(); refreshCloud(); }
        if (voicePopup.classList.contains("visible")) { refreshVoiceStatus(); refreshFollowStatus(); }
    }, 500);
})();
