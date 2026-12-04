"""Submit the report's experiment matrix to the running web console (POST /api/runs, /api/sweeps).
Writes manifest.json: name -> run id (and sweep name -> list of (value, run id))."""
import json
import sys
import urllib.request
from pathlib import Path

API = "http://localhost:8765/api"
OUT = Path(__file__).with_name("manifest.json")    # report/src/manifest.json


def post(path, body):
    req = urllib.request.Request(API + path, data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(req, timeout=30).read())


MISMATCH = {"model.link": False, "robot.B1": 1.1, "robot.B2": 1.1, "robot.B3": 1.1}
PERFECT = {"sense.mode": "perfect (true state)"}
runs = {
    # A: task gallery, baseline set-up (model plant, IMU + encoders, PID)
    "A_figure8": {"traj.preset": "figure8"},
    "A_rectangle": {"traj.preset": "rectangle"},
    "A_wrist": {"traj.preset": "wrist"},
    "A_text": {"traj.preset": "text"},
    "A_circle_free": {"traj.preset": "circle", "traj.duration": 16.0},
    "A_hold_kicks": {"traj.preset": "hold", "traj.kicks": True},
    "A_line": {"traj.preset": "line"},
    # B: sensing (figure-eight, model plant)
    "B_perfect": {"traj.preset": "figure8", **PERFECT},
    "B_imu_only": {"traj.preset": "figure8", "sense.mode": "IMU only (model-aided)"},
    "B_enc_only": {"traj.preset": "figure8", "sense.mode": "tendon encoders only"},
    # C: controller variants with the robot 10 % stiffer than the model in every segment
    "C_PD_mis": {"traj.preset": "figure8", **MISMATCH, "ctrl.wi_ratio": 0.0},
    "C_PID_mis": {"traj.preset": "figure8", **MISMATCH},
    "C_PIDqs_mis": {"traj.preset": "figure8", **MISMATCH, "ctrl.feedforward": "quasi-static"},
    "C_PD_mis_perfect": {"traj.preset": "figure8", **MISMATCH, "ctrl.wi_ratio": 0.0, **PERFECT},
    "C_PID_mis_perfect": {"traj.preset": "figure8", **MISMATCH, **PERFECT},
    "C_PD_match": {"traj.preset": "figure8", "ctrl.wi_ratio": 0.0},
    "C_PIDqs_match": {"traj.preset": "figure8", "ctrl.feedforward": "quasi-static"},
    # D: plants (figure-eight, IMU + encoders, PID unless noted)
    "D_model_rk4": {"traj.preset": "figure8", "sim.integrator": "explicit RK4"},
    "D_sofa_beams": {"traj.preset": "figure8", "sim.plant": "SOFA beams", "sim.sections": 20},
    "D_sofa_beams_PD": {"traj.preset": "figure8", "sim.plant": "SOFA beams", "sim.sections": 20,
                        "ctrl.wi_ratio": 0.0},
    "D_sofa_beams_perfect": {"traj.preset": "figure8", "sim.plant": "SOFA beams",
                             "sim.sections": 20, **PERFECT},
    "D_sofa_beams_imu": {"traj.preset": "figure8", "sim.plant": "SOFA beams", "sim.sections": 20,
                         "sense.mode": "IMU only (model-aided)"},
    "D_sofa_cosserat": {"traj.preset": "figure8", "sim.plant": "SOFA Cosserat",
                        "sim.sections": 20},
    "D_sofa_cosserat_perfect": {"traj.preset": "figure8", "sim.plant": "SOFA Cosserat",
                                "sim.sections": 20, **PERFECT},
    # IMU grades (figure-eight, model plant)
    "G_tactical_enc": {"traj.preset": "figure8", "sense.imu": "tactical"},
    "G_mems_enc": {"traj.preset": "figure8", "sense.imu": "consumer MEMS"},
    "G_tactical_imu": {"traj.preset": "figure8", "sense.imu": "tactical",
                       "sense.mode": "IMU only (model-aided)"},
    "G_mems_imu": {"traj.preset": "figure8", "sense.imu": "consumer MEMS",
                   "sense.mode": "IMU only (model-aided)"},
}
sweeps = {
    "E_speed": ({"traj.preset": "circle"}, "traj.duration", [5, 6, 8, 10, 13, 16, 20, 24]),
    "E_B1_PID": ({"traj.preset": "figure8", "model.link": False}, "robot.B1",
                 [0.7, 0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.3]),
    "E_B1_PD": ({"traj.preset": "figure8", "model.link": False, "ctrl.wi_ratio": 0.0}, "robot.B1",
                [0.7, 0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.3]),
    "E_mass_PID": ({"traj.preset": "figure8", "model.link": False}, "robot.m",
                   [0.05, 0.075, 0.1, 0.125, 0.15, 0.2, 0.3]),
    "E_mass_PD": ({"traj.preset": "figure8", "model.link": False, "ctrl.wi_ratio": 0.0}, "robot.m",
                  [0.05, 0.075, 0.1, 0.125, 0.15, 0.2, 0.3]),
    "E_kick": ({"traj.preset": "hold", "traj.kicks": True}, "traj.kick_size",
               [0.2, 0.4, 0.8, 1.2, 1.6, 2.0]),
    "E_kick_PD": ({"traj.preset": "hold", "traj.kicks": True, "ctrl.wi_ratio": 0.0},
                  "traj.kick_size", [0.2, 0.4, 0.8, 1.2, 1.6, 2.0]),
    "E_wn": ({"traj.preset": "figure8", **MISMATCH, "ctrl.wi_ratio": 0.0}, "ctrl.wn_xy",
             [2, 3, 4, 5, 6, 8, 10]),
}

only = set(sys.argv[1:])
man = json.loads(OUT.read_text()) if OUT.exists() else {"runs": {}, "sweeps": {}}
for name, cfg in runs.items():
    if (only and name not in only) or name in man["runs"]:
        continue
    man["runs"][name] = post("/runs", {"config": cfg, "label": f"report {name}"})["id"]
for name, (cfg, key, values) in sweeps.items():
    if (only and name not in only) or name in man["sweeps"]:
        continue
    r = post("/sweeps", {"config": cfg, "key": key, "values": values, "label": f"report {name}"})
    man["sweeps"][name] = {"key": key, "values": values, "ids": r["runs"]}
OUT.write_text(json.dumps(man, indent=1))
print(len(man["runs"]), "runs,", sum(len(s["ids"]) for s in man["sweeps"].values()), "sweep runs")
