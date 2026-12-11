"""
Zero-Dependency Python 3 Client for PROJECT ATLAS.

Uses only the Python standard library (`http.client`, `urllib.parse`, `json`, `os`)
with persistent HTTP keep-alive connections so Python controllers can run dense
kinematics and collision queries quickly without installing extra packages.

When launched via `candidate/atlas.config.json` (`mode: "command"`), the simulator
sets `ATLAS_SIM_URL` automatically.
"""

from __future__ import annotations

import http.client
import json
import os
import urllib.parse
from typing import Any, Dict, List, Optional


class AtlasClient:
    def __init__(self, sim_url: Optional[str] = None, timeout: float = 10.0) -> None:
        self._conn: Optional[http.client.HTTPConnection] = None
        self.sim_url = (sim_url or os.environ.get("ATLAS_SIM_URL") or "").rstrip("/")
        if not self.sim_url:
            raise RuntimeError(
                "ATLAS_SIM_URL is not set. Run this script via `npm run sim` / `npm run validate` "
                "(with candidate/atlas.config.json mode='command'), or pass sim_url explicitly."
            )
        parsed = urllib.parse.urlparse(self.sim_url)
        if parsed.scheme not in ("http", "https") or not parsed.hostname:
            raise ValueError(f"Invalid ATLAS_SIM_URL: {self.sim_url!r}")
        self._scheme = parsed.scheme
        self._host = parsed.hostname
        self._port = parsed.port or (443 if parsed.scheme == "https" else 80)
        self._tool_path = f"{parsed.path.rstrip('/')}/tool"
        self.timeout = timeout

    def _get_conn(self) -> http.client.HTTPConnection:
        if self._conn is None:
            cls = http.client.HTTPSConnection if self._scheme == "https" else http.client.HTTPConnection
            self._conn = cls(self._host, self._port, timeout=self.timeout)
        return self._conn

    def close(self) -> None:
        if self._conn is not None:
            try:
                self._conn.close()
            finally:
                self._conn = None

    def __enter__(self) -> "AtlasClient":
        return self

    def __exit__(self, *_: Any) -> None:
        self.close()

    def __del__(self) -> None:
        self.close()

    def call(self, tool: str, *args: Any) -> Dict[str, Any]:
        payload = json.dumps({"tool": tool, "args": list(args)}).encode("utf-8")
        headers = {
            "Content-Type": "application/json",
            "Connection": "keep-alive",
        }
        for attempt in range(2):
            conn = self._get_conn()
            try:
                conn.request("POST", self._tool_path, body=payload, headers=headers)
                resp = conn.getresponse()
                body = resp.read().decode("utf-8")
                if resp.status >= 400:
                    raise RuntimeError(f"Tool bridge HTTP {resp.status}: {body}")
                return json.loads(body)
            except (http.client.HTTPException, OSError):
                self.close()
                if attempt == 1:
                    raise
        raise RuntimeError("Unreachable")

    # --- Sensing & Inspection ---
    def get_robot_spec(self) -> Dict[str, Any]:
        return self.call("getRobotSpec")

    def get_robot_state(self) -> Dict[str, Any]:
        return self.call("getRobotState")

    def get_joint_positions(self) -> Dict[str, Any]:
        return self.call("getJointPositions")

    def get_end_effector_pose(self) -> Dict[str, Any]:
        return self.call("getEndEffectorPose")

    def scan_environment(self) -> Dict[str, Any]:
        return self.call("scanEnvironment")

    def get_object_pose(self, object_id: str) -> Dict[str, Any]:
        return self.call("getObjectPose", object_id)

    def inspect_gripper(self) -> Dict[str, Any]:
        return self.call("inspectGripper")

    def get_mission_status(self) -> Dict[str, Any]:
        return self.call("getMissionStatus")

    def get_execution_logs(self) -> Dict[str, Any]:
        return self.call("getExecutionLogs")

    # --- Kinematics & Collision ---
    def compute_fk(self, joints: List[float]) -> Dict[str, Any]:
        return self.call("computeFK", joints)

    def solve_ik(self, target_pose: Dict[str, Any], options: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        return self.call("solveIK", target_pose, options or {})

    def create_top_down_pose(self, position: List[float], yaw: float = 0.0) -> Dict[str, Any]:
        return self.call("createTopDownPose", position, yaw)

    def check_collision(self, configuration: Any, options: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        return self.call("checkCollision", configuration, options or {})

    # --- Actuation & Control ---
    def move_joints(self, joints: List[float], options: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        return self.call("moveJoints", joints, options or {})

    def move_to_pose(self, target_pose: Dict[str, Any], options: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        return self.call("moveToPose", target_pose, options or {})

    def close_gripper(self) -> Dict[str, Any]:
        return self.call("closeGripper")

    def open_gripper(self) -> Dict[str, Any]:
        return self.call("openGripper")

    def reset_simulation(self, options: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        return self.call("resetSimulation", options or {})

    def set_planned_path(self, waypoints: List[List[float]]) -> Dict[str, Any]:
        return self.call("setPlannedPath", waypoints)
