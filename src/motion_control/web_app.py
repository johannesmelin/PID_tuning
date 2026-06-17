from __future__ import annotations

from dataclasses import asdict
from datetime import datetime, timezone
import argparse
import os
from pathlib import Path
import signal
import threading
import time
from typing import Any

from flask import Flask, Response, jsonify, request

from .arm import (
    DEFAULT_AXES,
    PARKING_POSITION,
    CanConfig,
    MotorConfig,
    PinchmanArm,
    PinchmanGeometry,
)
from .motor_protocol import PID_FIELDS, PidBytes


DEFAULT_ZERO_FILE = Path(__file__).resolve().parents[2] / "configs" / "pinchman_zero.json"
DEFAULT_MAX_SPEED_DPS = 30


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def parse_xyz(payload: dict[str, Any], key: str) -> tuple[float, float, float]:
    value = payload.get(key)
    if not isinstance(value, dict):
        raise ValueError(f"{key} must be an object with x_mm, y_mm, z_mm")
    return (
        float(value["x_mm"]),
        float(value["y_mm"]),
        float(value["z_mm"]),
    )


def parse_pid(payload: dict[str, Any]) -> PidBytes:
    values = {}
    for name in PID_FIELDS:
        raw_value = payload.get(name)
        if raw_value is None or raw_value == "":
            raise ValueError(f"{name} is required")
        value = float(raw_value)
        if value < 0 or value > 255:
            raise ValueError(f"{name} must be in 0..255")
        values[name] = value
    return PidBytes(**values)


class MotionControlApp:
    def __init__(
        self,
        arm: PinchmanArm,
        default_speed_dps: int = 5,
        max_speed_dps: int = DEFAULT_MAX_SPEED_DPS,
    ) -> None:
        self.arm = arm
        self.default_speed_dps = default_speed_dps
        self.max_speed_dps = max_speed_dps
        self._lock = threading.RLock()
        self._action_lock = threading.RLock()
        self._stop_event = threading.Event()
        self._monitor_thread: threading.Thread | None = None
        self._last_error: str | None = None
        self._last_action: str | None = None
        self._current_position: tuple[float, float, float] | None = None
        self._motion_running = False
        self._motion_message = "väntar"
        self._last_motion_plan: dict[str, Any] | None = None
        self._axes_status = self._empty_axes_status()

    def _empty_axes_status(self) -> dict[str, dict[str, Any]]:
        return {
            axis.name: {
                "motor_id": f"0x{axis.motor_id:X}",
                "angle_deg": None,
                "angle_hundredths": None,
                "relative_deg": None,
                "pid": None,
                "position_accel_dps_s": None,
                "position_decel_dps_s": None,
                "last_error": None,
            }
            for axis in self.arm.axes
        }

    def start_monitor(self) -> None:
        if self._monitor_thread is not None and self._monitor_thread.is_alive():
            return
        self._stop_event.clear()
        self._monitor_thread = threading.Thread(target=self._monitor_loop, daemon=True)
        self._monitor_thread.start()

    def stop_monitor(self) -> None:
        self._stop_event.set()
        if self._monitor_thread is not None:
            self._monitor_thread.join(timeout=2.0)

    def _monitor_loop(self) -> None:
        last_param_refresh = 0.0
        while not self._stop_event.is_set():
            try:
                angles = self.arm.read_angles()
                relative = self.arm.relative_angles(angles)
                current_position = self.arm.current_xyz_from_angles(angles)
                update: dict[str, dict[str, Any]] = {}
                for axis in self.arm.axes:
                    controller = self.arm.controllers[axis.name]
                    update[axis.name] = {
                        "motor_id": f"0x{axis.motor_id:X}",
                        "angle_deg": angles[axis.name] / 100.0,
                        "angle_hundredths": angles[axis.name],
                        "relative_deg": relative.get(axis.name),
                        "last_error": controller.last_error,
                    }

                now = time.time()
                if now - last_param_refresh >= 1.0:
                    last_param_refresh = now
                    pids = self.arm.read_pid_all()
                    accels = self.arm.read_accel_all()
                    for axis in self.arm.axes:
                        if pids[axis.name] is not None:
                            update[axis.name]["pid"] = pids[axis.name].as_dict()
                        axis_accel = accels[axis.name]
                        if axis_accel.position_accel_dps_s is not None:
                            update[axis.name]["position_accel_dps_s"] = (
                                axis_accel.position_accel_dps_s
                            )
                        if axis_accel.position_decel_dps_s is not None:
                            update[axis.name]["position_decel_dps_s"] = (
                                axis_accel.position_decel_dps_s
                            )
                with self._lock:
                    for name, values in update.items():
                        self._axes_status[name].update(values)
                    self._current_position = current_position
                    self._last_error = None
            except Exception as exc:  # noqa: BLE001 - monitor must keep running.
                with self._lock:
                    self._last_error = str(exc)
            time.sleep(0.1)

    def status_payload(self) -> dict[str, Any]:
        with self._lock:
            return {
                "connected": self._last_error is None,
                "last_error": self._last_error,
                "last_action": self._last_action,
                "axes": self._axes_status,
                "current_position_mm": (
                    None
                    if self._current_position is None
                    else [float(value) for value in self._current_position]
                ),
                "motion": {
                    "running": self._motion_running,
                    "message": self._motion_message,
                    "last_plan": self._last_motion_plan,
                },
                "geometry": asdict(self.arm.geometry),
                "zero_loaded": self.arm.zero_loaded(),
                "default_speed_dps": self.default_speed_dps,
                "max_speed_dps": self.max_speed_dps,
                "zero_file": str(self.arm.zero_file),
            }

    def _run_action(self, name: str, callback) -> Response:
        with self._action_lock:
            try:
                result = callback()
                with self._lock:
                    self._last_action = name
                    self._last_error = None
                payload = self.status_payload()
                payload[name] = result
                return jsonify(payload)
            except Exception as exc:  # noqa: BLE001 - errors should be visible in UI.
                with self._lock:
                    self._last_action = name
                    self._last_error = str(exc)
                payload = self.status_payload()
                payload["error"] = str(exc)
                return jsonify(payload), 400

    def _speed_from_payload(self, payload: dict[str, Any]) -> int:
        speed = int(payload.get("speed_dps", self.default_speed_dps))
        if not 1 <= speed <= self.max_speed_dps:
            raise ValueError(f"speed_dps must be 1..{self.max_speed_dps}")
        return speed

    def write_zero(self) -> dict[str, Any]:
        zero = self.arm.write_zero()
        with self._lock:
            self._current_position = None
            self._motion_message = "zero sparad"
        return zero

    def move_to_zero(self, speed_dps: int) -> dict[str, Any]:
        targets = self.arm.move_to_zero(speed_dps)
        with self._lock:
            self._current_position = None
            self._last_motion_plan = (
                None if self.arm.last_motion_plan is None else self.arm.last_motion_plan.as_dict()
            )
            self._motion_message = "vid zero"
        return {"targets": targets}

    def goto_parking(self, speed_dps: int) -> dict[str, Any]:
        angles, targets = self.arm.goto_xyz(*PARKING_POSITION, speed_dps=speed_dps)
        with self._lock:
            self._current_position = PARKING_POSITION
            self._last_motion_plan = (
                None if self.arm.last_motion_plan is None else self.arm.last_motion_plan.as_dict()
            )
            self._motion_message = "vid parking"
        return {"position_mm": PARKING_POSITION, "joint_angles": asdict(angles), "targets": targets}

    def run_motion_plan(
        self,
        next_position: tuple[float, float, float],
        after_position: tuple[float, float, float],
        delay_ms: int,
        speed_dps: int,
    ) -> dict[str, Any]:
        if delay_ms < 0:
            raise ValueError("delay_ms must be >= 0")
        with self._lock:
            self._motion_running = True
            self._motion_message = "går till nästa position"
        try:
            first_angles, first_targets = self.arm.goto_xyz(*next_position, speed_dps=speed_dps)
            with self._lock:
                self._current_position = next_position
                self._last_motion_plan = (
                    None if self.arm.last_motion_plan is None else self.arm.last_motion_plan.as_dict()
                )
                self._motion_message = f"väntar {delay_ms} ms"
            time.sleep(delay_ms / 1000.0)
            with self._lock:
                self._motion_message = "går till position därefter"
            second_angles, second_targets = self.arm.goto_xyz(*after_position, speed_dps=speed_dps)
            with self._lock:
                self._current_position = after_position
                self._last_motion_plan = (
                    None if self.arm.last_motion_plan is None else self.arm.last_motion_plan.as_dict()
                )
                self._motion_message = "motion_planner klar"
            return {
                "next": {
                    "position_mm": next_position,
                    "joint_angles": asdict(first_angles),
                    "targets": first_targets,
                },
                "after": {
                    "position_mm": after_position,
                    "joint_angles": asdict(second_angles),
                    "targets": second_targets,
                },
                "delay_ms": delay_ms,
            }
        finally:
            with self._lock:
                self._motion_running = False

    def stop_all(self) -> dict[str, Any]:
        self.arm.stop_all()
        with self._lock:
            self._motion_running = False
            self._motion_message = "stoppad"
        return {"stopped": True}

    def refresh_parameters(self) -> dict[str, Any]:
        pids = self.arm.read_pid_all()
        accels = self.arm.read_accel_all()
        with self._lock:
            for axis in self.arm.axes:
                if pids[axis.name] is not None:
                    self._axes_status[axis.name]["pid"] = pids[axis.name].as_dict()
                axis_accel = accels[axis.name]
                if axis_accel.position_accel_dps_s is not None:
                    self._axes_status[axis.name]["position_accel_dps_s"] = (
                        axis_accel.position_accel_dps_s
                    )
                if axis_accel.position_decel_dps_s is not None:
                    self._axes_status[axis.name]["position_decel_dps_s"] = (
                        axis_accel.position_decel_dps_s
                    )
        return {"refreshed_at": utc_now()}

    def write_pid_ram(self, axis_name: str, pid: PidBytes) -> dict[str, Any]:
        self.arm.write_pid_ram(axis_name, pid)
        self.refresh_parameters()
        return {"axis": axis_name, "pid": pid.as_dict(), "storage": "RAM"}

    def write_accel(self, axis_name: str, accel_dps_s: int, decel_dps_s: int) -> dict[str, Any]:
        self.arm.write_accel(axis_name, accel_dps_s, decel_dps_s)
        self.refresh_parameters()
        return {
            "axis": axis_name,
            "position_accel_dps_s": accel_dps_s,
            "position_decel_dps_s": decel_dps_s,
            "storage": "RAM+ROM",
        }

    def create_flask_app(self) -> Flask:
        app = Flask(__name__)

        @app.get("/")
        def index():
            return Response(INDEX_HTML, mimetype="text/html")

        @app.get("/api/status")
        def status():
            return jsonify(self.status_payload())

        @app.post("/api/write_zero")
        def api_write_zero():
            return self._run_action("write_zero", self.write_zero)

        @app.post("/api/move_to_zero")
        def api_move_to_zero():
            payload = request.get_json(silent=True) or {}
            speed = self._speed_from_payload(payload)
            return self._run_action("move_to_zero", lambda: self.move_to_zero(speed))

        @app.post("/api/goto_parking")
        def api_goto_parking():
            payload = request.get_json(silent=True) or {}
            speed = self._speed_from_payload(payload)
            return self._run_action("goto_parking", lambda: self.goto_parking(speed))

        @app.post("/api/motion_plan")
        def api_motion_plan():
            payload = request.get_json(silent=True) or {}
            speed = self._speed_from_payload(payload)
            delay_ms = int(payload.get("delay_ms", 0))
            next_position = parse_xyz(payload, "next_position")
            after_position = parse_xyz(payload, "after_position")
            return self._run_action(
                "motion_plan",
                lambda: self.run_motion_plan(next_position, after_position, delay_ms, speed),
            )

        @app.post("/api/stop")
        def api_stop():
            return self._run_action("stop", self.stop_all)

        @app.post("/api/refresh_parameters")
        def api_refresh_parameters():
            return self._run_action("refresh_parameters", self.refresh_parameters)

        @app.post("/api/motor/<axis_name>/pid")
        def api_write_pid(axis_name: str):
            payload = request.get_json(silent=True) or {}
            return self._run_action(
                "write_pid",
                lambda: self.write_pid_ram(axis_name, parse_pid(payload)),
            )

        @app.post("/api/motor/<axis_name>/accel")
        def api_write_accel(axis_name: str):
            payload = request.get_json(silent=True) or {}
            return self._run_action(
                "write_accel",
                lambda: self.write_accel(
                    axis_name,
                    int(payload["position_accel_dps_s"]),
                    int(payload["position_decel_dps_s"]),
                ),
            )

        @app.post("/api/quit")
        def api_quit():
            def quit_now() -> dict[str, Any]:
                self.stop_all()
                threading.Timer(0.3, lambda: os.kill(os.getpid(), signal.SIGINT)).start()
                return {"quitting": True}

            return self._run_action("quit", quit_now)

        return app

    def run(self, host: str, port: int) -> None:
        self.start_monitor()
        app = self.create_flask_app()
        print(f"Motion control interface: http://{host}:{port}")
        app.run(host=host, port=port, threaded=True, use_reloader=False)

    def close(self) -> None:
        self.stop_monitor()
        self.arm.close()


INDEX_HTML = """<!doctype html>
<html lang="sv">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Motion Control</title>
  <style>
    :root { color-scheme: light; font-family: Arial, Helvetica, sans-serif; color: #17222b; background: #edf1f3; }
    * { box-sizing: border-box; }
    body { margin: 0; min-height: 100vh; background: #edf1f3; }
    header { display: flex; justify-content: space-between; align-items: center; gap: 16px; padding: 14px 20px; background: #fff; border-bottom: 1px solid #cad5dc; }
    h1 { margin: 0; font-size: 21px; letter-spacing: 0; }
    h2 { margin: 0; font-size: 15px; letter-spacing: 0; }
    main { display: grid; grid-template-columns: minmax(320px, 430px) minmax(620px, 1fr); gap: 16px; padding: 16px 20px; align-items: start; }
    section { display: grid; gap: 12px; min-width: 0; }
    .panel { background: #fff; border: 1px solid #cad5dc; border-radius: 6px; padding: 13px; display: grid; gap: 11px; }
    .buttons { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 9px; }
    .grid2 { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 9px; }
    .grid3 { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 9px; }
    label { display: grid; gap: 5px; font-size: 13px; font-weight: 700; color: #4b5963; }
    input { width: 100%; min-height: 36px; border: 1px solid #aab7c0; border-radius: 6px; padding: 7px 9px; font-size: 14px; color: #17222b; background: #fff; }
    button { min-height: 38px; border: 0; border-radius: 6px; padding: 8px 10px; font-weight: 700; font-size: 13px; color: #fff; background: #245b75; cursor: pointer; }
    button.secondary { background: #5a6a75; }
    button.stop { background: #a53131; }
    button:disabled { opacity: 0.5; cursor: not-allowed; }
    table { width: 100%; border-collapse: collapse; font-size: 13px; table-layout: fixed; }
    th, td { border-bottom: 1px solid #d8e0e5; padding: 7px 6px; text-align: left; vertical-align: middle; }
    th { color: #50606a; font-size: 12px; background: #f5f7f8; }
    td input { min-height: 32px; padding: 5px 7px; font-size: 13px; }
    .message { min-height: 28px; padding: 7px 9px; border-radius: 6px; background: #fff5df; color: #714500; font-size: 13px; }
    .ok { background: #e7f4ec; color: #12592f; }
    .compact { margin: 0; padding: 9px; background: #f7f9fa; border: 1px solid #d8e0e5; border-radius: 6px; min-height: 38px; white-space: pre-wrap; font-size: 13px; }
    .wide { grid-column: 1 / -1; }
    @media (max-width: 980px) { main { grid-template-columns: 1fr; } }
  </style>
</head>
<body>
  <header>
    <h1>Motion Control</h1>
    <div id="connection" class="message">startar</div>
  </header>
  <main>
    <section>
      <div class="panel">
        <h2>Arm</h2>
        <label>Speed dps
          <input id="speedDps" type="number" min="1" max="30" step="1" value="5">
        </label>
        <div id="speedMessage" class="message ok"></div>
        <div class="buttons">
          <button id="writeZero" type="button">write_zero</button>
          <button id="moveToZero" type="button">move_to_zero</button>
          <button id="gotoParking" type="button">go_to_parking</button>
          <button id="stop" class="stop" type="button">stop</button>
          <button id="quit" class="secondary wide" type="button">quit</button>
        </div>
        <pre id="actionStatus" class="compact">väntar</pre>
      </div>

      <div class="panel">
        <h2>Motion Planner</h2>
        <table>
          <thead>
            <tr><th>rad</th><th>x</th><th>y</th><th>z</th></tr>
          </thead>
          <tbody>
            <tr>
              <td>nu</td>
              <td><input id="currentX" readonly></td>
              <td><input id="currentY" readonly></td>
              <td><input id="currentZ" readonly></td>
            </tr>
            <tr>
              <td>nästa</td>
              <td><input id="nextX" type="number" step="1" value="150"></td>
              <td><input id="nextY" type="number" step="1" value="520"></td>
              <td><input id="nextZ" type="number" step="1" value="0"></td>
            </tr>
            <tr>
              <td>därefter</td>
              <td><input id="afterX" type="number" step="1" value="150"></td>
              <td><input id="afterY" type="number" step="1" value="520"></td>
              <td><input id="afterZ" type="number" step="1" value="0"></td>
            </tr>
          </tbody>
        </table>
        <div class="grid2">
          <label>Delay ms
            <input id="delayMs" type="number" min="0" max="60000" step="10" value="300">
          </label>
          <label>&nbsp;
            <button id="runPlan" type="button">kör motion_planner</button>
          </label>
        </div>
        <div id="workspaceMessage" class="message ok"></div>
      </div>
    </section>

    <section>
      <div class="panel">
        <h2>Motorstatus</h2>
        <table>
          <thead>
            <tr>
              <th>motor</th><th>vinkel</th><th>relativ</th><th>PID</th><th>ACC</th><th>DEC</th>
            </tr>
          </thead>
          <tbody id="motorStatusRows"></tbody>
        </table>
      </div>

      <div class="panel">
        <h2>Nya PID / ACC / DEC</h2>
        <table>
          <thead>
            <tr>
              <th>motor</th><th>curr P</th><th>curr I</th><th>speed P</th><th>speed I</th><th>pos P</th><th>pos I</th><th>ACC</th><th>DEC</th><th></th>
            </tr>
          </thead>
          <tbody id="parameterRows"></tbody>
        </table>
        <div class="buttons">
          <button id="refreshParameters" type="button">läs parametrar</button>
        </div>
      </div>
    </section>
  </main>
  <script>
    var axisNames = ["inner", "outer", "turn"];
    var lastStatus = null;
    var busy = false;
    var connection = document.getElementById("connection");
    var actionStatus = document.getElementById("actionStatus");
    var speedMessage = document.getElementById("speedMessage");
    var workspaceMessage = document.getElementById("workspaceMessage");
    var motorStatusRows = document.getElementById("motorStatusRows");
    var parameterRows = document.getElementById("parameterRows");

    function fmt(value, digits) {
      return value === null || value === undefined ? "-" : Number(value).toFixed(digits);
    }

    function speedDps() {
      return Number(document.getElementById("speedDps").value);
    }

    function maxSpeedDps() {
      return Number((lastStatus && lastStatus.max_speed_dps) || document.getElementById("speedDps").max || 30);
    }

    function isSpeedValid() {
      var speed = speedDps();
      var maxSpeed = maxSpeedDps();
      return isFinite(speed) && speed >= 1 && speed <= maxSpeed;
    }

    function updateSpeedMessage(data) {
      var input = document.getElementById("speedDps");
      if (data && data.max_speed_dps) input.max = data.max_speed_dps;
      var maxSpeed = maxSpeedDps();
      var ok = isSpeedValid();
      if (ok) {
        speedMessage.textContent = "";
        speedMessage.classList.add("ok");
        input.setCustomValidity("");
      } else {
        speedMessage.textContent = "speed_dps måste vara 1.." + maxSpeed;
        speedMessage.classList.remove("ok");
        input.setCustomValidity(speedMessage.textContent);
      }
      return ok;
    }

    function xyz(prefix) {
      return {
        x_mm: Number(document.getElementById(prefix + "X").value),
        y_mm: Number(document.getElementById(prefix + "Y").value),
        z_mm: Number(document.getElementById(prefix + "Z").value)
      };
    }

    function postJson(url, payload) {
      busy = true;
      setButtons();
      return fetch(url, {
        method: "POST",
        headers: {"Content-Type": "application/json"},
        body: JSON.stringify(payload || {})
      }).then(function(response) {
        return response.json().then(function(data) {
          if (!response.ok) throw new Error(data.error || "fel");
          lastStatus = data;
          render(data);
          return data;
        });
      }).catch(function(error) {
        actionStatus.textContent = "Fel: " + error.message;
      }).finally(function() {
        busy = false;
        setButtons();
        fetchStatus();
      });
    }

    function setButtons() {
      Array.prototype.forEach.call(document.querySelectorAll("button"), function(button) {
        button.disabled = busy;
      });
      document.getElementById("stop").disabled = false;
      var speedOk = updateSpeedMessage(lastStatus);
      var workspaceOk = true;
      if (lastStatus && lastStatus.geometry) {
        workspaceOk = isPositionValid(xyz("next"), lastStatus.geometry || {}) &&
          isPositionValid(xyz("after"), lastStatus.geometry || {});
      }
      ["moveToZero", "gotoParking"].forEach(function(id) {
        document.getElementById(id).disabled = busy || !speedOk;
      });
      document.getElementById("runPlan").disabled = busy || !speedOk || !workspaceOk;
    }

    function pidText(pid) {
      if (!pid) return "-";
      var mode = pid._mode ? " [" + pid._mode + "]" : "";
      return "cP=" + fmtPidValue(pid.torque_p) + " cI=" + fmtPidValue(pid.torque_i) +
        " sP=" + fmtPidValue(pid.speed_p) + " sI=" + fmtPidValue(pid.speed_i) +
        " pP=" + fmtPidValue(pid.position_p) + " pI=" + fmtPidValue(pid.position_i) + mode;
    }

    function fmtPidValue(value) {
      if (value === null || value === undefined) return "-";
      var number = Number(value);
      if (!isFinite(number)) return "-";
      return Math.abs(number - Math.round(number)) < 0.0001
        ? String(Math.round(number))
        : number.toFixed(3);
    }

    function render(data) {
      connection.textContent = data.connected ? "ansluten" : "fel";
      connection.classList.toggle("ok", Boolean(data.connected));
      actionStatus.textContent =
        (data.motion ? data.motion.message : "väntar") +
        (data.last_error ? "\\n" + data.last_error : "");
      updateSpeedMessage(data);

      var current = data.current_position_mm;
      document.getElementById("currentX").value = current ? current[0].toFixed(1) : "";
      document.getElementById("currentY").value = current ? current[1].toFixed(1) : "";
      document.getElementById("currentZ").value = current ? current[2].toFixed(1) : "";

      motorStatusRows.innerHTML = "";
      axisNames.forEach(function(name) {
        var axis = data.axes[name] || {};
        var tr = document.createElement("tr");
        tr.innerHTML =
          "<td>" + name + "<br>" + (axis.motor_id || "") + "</td>" +
          "<td>" + fmt(axis.angle_deg, 2) + "</td>" +
          "<td>" + fmt(axis.relative_deg, 2) + "</td>" +
          "<td>" + pidText(axis.pid) + "</td>" +
          "<td>" + (axis.position_accel_dps_s || "-") + "</td>" +
          "<td>" + (axis.position_decel_dps_s || "-") + "</td>";
        motorStatusRows.appendChild(tr);
      });

      if (!parameterRows.dataset.ready) {
        buildParameterRows(data);
      } else {
        fillEmptyParameterInputs(data);
      }
      updateWorkspaceMessage(data.geometry || {});
    }

    function buildParameterRows(data) {
      parameterRows.innerHTML = "";
      axisNames.forEach(function(name) {
        var tr = document.createElement("tr");
        tr.innerHTML =
          "<td>" + name + "</td>" +
          inputHtml(name, "torque_p", 0, 255) +
          inputHtml(name, "torque_i", 0, 255) +
          inputHtml(name, "speed_p", 0, 255) +
          inputHtml(name, "speed_i", 0, 255) +
          inputHtml(name, "position_p", 0, 255) +
          inputHtml(name, "position_i", 0, 255) +
          inputHtml(name, "position_accel_dps_s", 100, 60000) +
          inputHtml(name, "position_decel_dps_s", 100, 60000) +
          "<td><button type='button' data-axis='" + name + "'>skriv</button></td>";
        parameterRows.appendChild(tr);
      });
      Array.prototype.forEach.call(parameterRows.querySelectorAll("button"), function(button) {
        button.addEventListener("click", function() { writeMotorParameters(button.dataset.axis); });
      });
      parameterRows.dataset.ready = "1";
      fillEmptyParameterInputs(data);
    }

    function inputHtml(axis, field, min, max) {
      var step = field.indexOf("_p") >= 0 || field.indexOf("_i") >= 0 ? "any" : "1";
      return "<td><input id='" + axis + "_" + field + "' type='number' min='" + min +
        "' max='" + max + "' step='" + step + "'></td>";
    }

    function fillEmptyParameterInputs(data) {
      axisNames.forEach(function(name) {
        var axis = data.axes[name] || {};
        var pid = axis.pid || {};
        ["torque_p", "torque_i", "speed_p", "speed_i", "position_p", "position_i"].forEach(function(field) {
          var input = document.getElementById(name + "_" + field);
          if (!input || pid[field] === undefined || pid[field] === null) return;
          if (input.value === "") input.value = pid[field];
        });
        ["position_accel_dps_s", "position_decel_dps_s"].forEach(function(field) {
          var input = document.getElementById(name + "_" + field);
          if (input && input.value === "" && axis[field] !== undefined && axis[field] !== null) input.value = axis[field];
        });
      });
    }

    function writeMotorParameters(axis) {
      var pidPayload = {};
      ["torque_p", "torque_i", "speed_p", "speed_i", "position_p", "position_i"].forEach(function(field) {
        var raw = document.getElementById(axis + "_" + field).value;
        pidPayload[field] = raw === "" ? null : Number(raw);
      });
      var accelPayload = {
        position_accel_dps_s: Number(document.getElementById(axis + "_position_accel_dps_s").value),
        position_decel_dps_s: Number(document.getElementById(axis + "_position_decel_dps_s").value)
      };
      postJson("/api/motor/" + axis + "/pid", pidPayload).then(function() {
        return postJson("/api/motor/" + axis + "/accel", accelPayload);
      });
    }

    function isPositionValid(pos, geometry) {
      if (!isFinite(pos.x_mm) || !isFinite(pos.y_mm) || !isFinite(pos.z_mm)) return false;
      var radial = Math.sqrt(pos.x_mm * pos.x_mm + pos.y_mm * pos.y_mm);
      var rawTurn = Math.atan2(pos.y_mm, pos.x_mm) * 180 / Math.PI;
      var turn = rawTurn <= 0 ? -(90 + rawTurn) : 90 - Math.abs(rawTurn);
      var maxZ = pos.y_mm > geometry.extended_z_min_y_mm
        ? geometry.max_extended_position_z_mm
        : geometry.max_position_z_mm;
      return pos.x_mm > geometry.min_x_mm && pos.x_mm < geometry.max_x_mm &&
        pos.z_mm > geometry.min_position_z_mm && pos.z_mm <= maxZ &&
        radial > geometry.min_distance_mm && radial < geometry.max_distance_mm &&
        Math.abs(turn) < geometry.max_turn_deg;
    }

    function updateWorkspaceMessage(geometry) {
      if (!geometry.min_x_mm) return;
      var ok = isPositionValid(xyz("next"), geometry) && isPositionValid(xyz("after"), geometry);
      workspaceMessage.textContent = ok ? "" : "utanför arbetsområdet";
      workspaceMessage.classList.toggle("ok", ok);
      document.getElementById("runPlan").disabled = busy || !ok || !isSpeedValid();
    }

    function fetchStatus() {
      fetch("/api/status")
        .then(function(response) { return response.json(); })
        .then(function(data) { lastStatus = data; render(data); setButtons(); })
        .catch(function(error) {
          connection.textContent = "ingen kontakt";
          connection.classList.remove("ok");
          actionStatus.textContent = error.message;
        });
    }

    ["nextX", "nextY", "nextZ", "afterX", "afterY", "afterZ"].forEach(function(id) {
      document.getElementById(id).addEventListener("input", function() {
        if (lastStatus) updateWorkspaceMessage(lastStatus.geometry || {});
      });
    });
    document.getElementById("speedDps").addEventListener("input", function() {
      updateSpeedMessage(lastStatus);
      if (lastStatus) updateWorkspaceMessage(lastStatus.geometry || {});
      setButtons();
    });

    document.getElementById("writeZero").addEventListener("click", function() { postJson("/api/write_zero", {}); });
    document.getElementById("moveToZero").addEventListener("click", function() { postJson("/api/move_to_zero", {speed_dps: speedDps()}); });
    document.getElementById("gotoParking").addEventListener("click", function() { postJson("/api/goto_parking", {speed_dps: speedDps()}); });
    document.getElementById("stop").addEventListener("click", function() { postJson("/api/stop", {}); });
    document.getElementById("quit").addEventListener("click", function() { postJson("/api/quit", {}); });
    document.getElementById("refreshParameters").addEventListener("click", function() { postJson("/api/refresh_parameters", {}); });
    document.getElementById("runPlan").addEventListener("click", function() {
      postJson("/api/motion_plan", {
        speed_dps: speedDps(),
        delay_ms: Number(document.getElementById("delayMs").value),
        next_position: xyz("next"),
        after_position: xyz("after")
      });
    });

    fetchStatus();
    setInterval(fetchStatus, 100);
  </script>
</body>
</html>
"""


def parse_int_auto(value: str) -> int:
    return int(value, 0)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5015)
    parser.add_argument("--can-backend", default="slcan")
    parser.add_argument("--can-channel", default="/dev/ttyACM0")
    parser.add_argument("--can-bitrate", type=int, default=1_000_000)
    parser.add_argument("--can-tty-baudrate", type=int, default=115_200)
    parser.add_argument("--zero-file", type=Path, default=DEFAULT_ZERO_FILE)
    parser.add_argument("--speed-dps", type=int, default=5)
    parser.add_argument("--max-speed-dps", type=int, default=DEFAULT_MAX_SPEED_DPS)
    parser.add_argument("--inner-id", type=parse_int_auto, default=0x141)
    parser.add_argument("--outer-id", type=parse_int_auto, default=0x142)
    parser.add_argument("--turn-id", type=parse_int_auto, default=0x143)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    axes = (
        DEFAULT_AXES[0].__class__("inner", args.inner_id, DEFAULT_AXES[0].direction),
        DEFAULT_AXES[1].__class__("outer", args.outer_id, DEFAULT_AXES[1].direction),
        DEFAULT_AXES[2].__class__("turn", args.turn_id, DEFAULT_AXES[2].direction),
    )
    arm = PinchmanArm.open(
        CanConfig(
            backend=args.can_backend,
            channel=args.can_channel,
            bitrate=args.can_bitrate,
            tty_baudrate=args.can_tty_baudrate,
        ),
        axes=axes,
        motor_config=MotorConfig(),
        geometry=PinchmanGeometry(),
        zero_file=args.zero_file,
    )
    app = MotionControlApp(
        arm,
        default_speed_dps=args.speed_dps,
        max_speed_dps=args.max_speed_dps,
    )
    try:
        app.run(args.host, args.port)
    except KeyboardInterrupt:
        pass
    finally:
        app.close()
    return 0
