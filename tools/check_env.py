"""T001 environment check for ALT.

Reports the machine, Python packages and Blender, loads the UR5e and the
Robotiq 2F-85 models, times simulation speed, tries to mount the gripper on
the arm, and renders one offscreen image of each model.

Usage: .venv/bin/python tools/check_env.py <run directory>
Writes env.json and PNG/XML outputs into the run directory. Never raises:
each check records "ok" or the exact error so the report is complete.
"""
import json
import platform
import shutil
import subprocess
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "sim" / "assets"
UR5E = ASSETS / "universal_robots_ur5e" / "scene.xml"
UR5E_ARM = ASSETS / "universal_robots_ur5e" / "ur5e.xml"
GRIPPER = ASSETS / "robotiq_2f85" / "2f85.xml"
GRIPPER_SCENE = ASSETS / "robotiq_2f85" / "scene.xml"


def record(results, name, fn):
    started = time.perf_counter()
    try:
        value = fn()
        results[name] = {"ok": True, "value": value}
    except Exception as exc:  # noqa: BLE001 - every failure is recorded, not raised
        results[name] = {"ok": False, "error": f"{type(exc).__name__}: {exc}",
                         "trace": traceback.format_exc(limit=3)}
    results[name]["seconds"] = round(time.perf_counter() - started, 3)
    print(f"[{'ok' if results[name]['ok'] else 'FAIL'}] {name}", flush=True)


def run(cmd):
    out = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
    return (out.stdout or out.stderr).strip()


def machine():
    info = {"platform": platform.platform(), "machine": platform.machine(),
            "python": sys.version.split()[0]}
    if sys.platform == "darwin":
        info["chip"] = run(["sysctl", "-n", "machdep.cpu.brand_string"])
        info["memory_gb"] = round(int(run(["sysctl", "-n", "hw.memsize"])) / 2**30, 1)
        info["cpu_cores"] = int(run(["sysctl", "-n", "hw.ncpu"]))
        info["macos"] = platform.mac_ver()[0]
    return info


def packages():
    import mujoco, numpy, scipy, PIL
    return {"mujoco": mujoco.__version__, "numpy": numpy.__version__,
            "scipy": scipy.__version__, "pillow": PIL.__version__}


def blender():
    candidates = [shutil.which("blender"), "/Applications/Blender.app/Contents/MacOS/Blender"]
    for path in candidates:
        if path and Path(path).exists():
            return {"path": path, "version": run([path, "--version"]).splitlines()[0]}
    raise FileNotFoundError("Blender executable not found on PATH or in /Applications")


def load_and_time(path, steps=2000):
    import mujoco
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    started = time.perf_counter()
    for _ in range(steps):
        mujoco.mj_step(model, data)
    wall = time.perf_counter() - started
    return {"nq": model.nq, "nu": model.nu, "nbody": model.nbody, "timestep_s": model.opt.timestep,
            "steps_per_s": round(steps / wall), "realtime_factor": round(steps * model.opt.timestep / wall, 1)}


def find_site(spec, name):
    for attr in ("site", "find_site"):
        fn = getattr(spec, attr, None)
        if fn:
            found = fn(name)
            if found is not None:
                return found
    raise LookupError(f"site {name!r} not found")


def mount_gripper(out_dir):
    """Try the MjSpec attach APIs of recent MuJoCo versions; report which worked."""
    import mujoco
    attempts = []

    def via_spec_attach():
        arm, hand = mujoco.MjSpec.from_file(str(UR5E_ARM)), mujoco.MjSpec.from_file(str(GRIPPER))
        arm.attach(hand, site=find_site(arm, "attachment_site"), prefix="gripper/")
        return arm

    def via_site_attach_body():
        arm, hand = mujoco.MjSpec.from_file(str(UR5E_ARM)), mujoco.MjSpec.from_file(str(GRIPPER))
        find_site(arm, "attachment_site").attach_body(hand.worldbody.first_body(), "gripper/", "")
        return arm

    for label, build in (("MjSpec.attach(site=...)", via_spec_attach),
                         ("site.attach_body(...)", via_site_attach_body)):
        try:
            spec = build()
            model = spec.compile()
            data = mujoco.MjData(model)
            for _ in range(500):
                mujoco.mj_step(model, data)
            (out_dir / "ur5e_2f85_combined.xml").write_text(spec.to_xml())
            names = [model.actuator(i).name for i in range(model.nu)]
            return {"method": label, "nq": model.nq, "nu": model.nu, "actuators": names,
                    "xml": "ur5e_2f85_combined.xml", "failed_attempts": attempts}
        except Exception as exc:  # noqa: BLE001
            attempts.append({"method": label, "error": f"{type(exc).__name__}: {exc}"})
    raise RuntimeError(f"no attach method worked: {attempts}")


def render(path, out_png):
    import mujoco
    from PIL import Image
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, height=480, width=640) as renderer:
        renderer.update_scene(data)
        Image.fromarray(renderer.render()).save(out_png)
    return {"png": out_png.name, "bytes": out_png.stat().st_size}


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: check_env.py <run directory>")
    out_dir = Path(sys.argv[1]).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    results = {}
    record(results, "machine", machine)
    record(results, "packages", packages)
    record(results, "blender", blender)
    record(results, "load_ur5e_scene", lambda: load_and_time(UR5E))
    record(results, "load_2f85_scene", lambda: load_and_time(GRIPPER_SCENE))
    record(results, "mount_gripper_on_arm", lambda: mount_gripper(out_dir))
    record(results, "render_ur5e", lambda: render(UR5E, out_dir / "ur5e.png"))
    record(results, "render_2f85", lambda: render(GRIPPER_SCENE, out_dir / "2f85.png"))
    (out_dir / "env.json").write_text(json.dumps(results, indent=2))
    failed = [k for k, v in results.items() if not v["ok"]]
    print(f"\n{len(results) - len(failed)}/{len(results)} checks passed" + (f"; failed: {', '.join(failed)}" if failed else ""))


if __name__ == "__main__":
    main()
