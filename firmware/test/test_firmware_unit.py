import os
import shutil
import subprocess
from pathlib import Path

FIRMWARE_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = FIRMWARE_DIR.parent
TEST_DIR = Path(__file__).resolve().parent


def _find_msvc_toolchain():
    vs_roots = [
        Path(r"C:\Program Files (x86)\Microsoft Visual Studio"),
        Path(r"C:\Program Files\Microsoft Visual Studio"),
    ]
    cl_candidates = []
    for root in vs_roots:
        if root.exists():
            cl_candidates.extend(root.glob("**/VC/Tools/MSVC/*/bin/Hostx64/x64/cl.exe"))
    if not cl_candidates:
        return None
    cl_exe = sorted(cl_candidates)[-1]
    msvc_root = cl_exe.parents[3]

    kits_root = Path(r"C:\Program Files (x86)\Windows Kits\10")
    inc_root = kits_root / "Include"
    lib_root = kits_root / "Lib"
    if not inc_root.exists() or not lib_root.exists():
        return None
    sdk_versions = sorted(p.name for p in inc_root.iterdir() if p.is_dir())
    if not sdk_versions:
        return None
    sdk_ver = sdk_versions[-1]

    includes = [
        str(msvc_root / "include"),
        str(inc_root / sdk_ver / "ucrt"),
        str(inc_root / sdk_ver / "um"),
        str(inc_root / sdk_ver / "shared"),
    ]
    libs = [
        str(msvc_root / "lib" / "x64"),
        str(lib_root / sdk_ver / "ucrt" / "x64"),
        str(lib_root / sdk_ver / "um" / "x64"),
    ]
    return cl_exe, includes, libs


def _compile_and_run(build_dir: Path) -> str:
    exe_path = build_dir / "test_rover_logic.exe"
    sources = [
        str(TEST_DIR / "test_rover_logic.cpp"),
        str(FIRMWARE_DIR / "src" / "local_map_2d.cpp"),
    ]
    inc_flags = [
        str(FIRMWARE_DIR / "include"),
        str(REPO_DIR / "contracts"),
    ]

    gxx = shutil.which("g++")
    clangxx = shutil.which("clang++")
    msvc = _find_msvc_toolchain()

    if gxx:
        cmd = [gxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-o", str(exe_path)]
        for inc in inc_flags:
            cmd.extend(["-I", inc])
        cmd.extend(sources)
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        assert res.returncode == 0, f"g++ build failed:\n{res.stdout}\n{res.stderr}"
    elif msvc is not None:
        cl_exe, msvc_incs, msvc_libs = msvc
        env = os.environ.copy()
        env["PATH"] = f"{cl_exe.parent};{env.get('PATH', '')}"
        env["INCLUDE"] = ";".join(msvc_incs)
        env["LIB"] = ";".join(msvc_libs)
        cmd = [
            str(cl_exe),
            "/nologo",
            "/std:c++17",
            "/EHsc",
            "/O2",
            "/W4",
            "/WX",
            *(f"/I{inc}" for inc in inc_flags),
            *sources,
            f"/Fo{build_dir}\\",
            f"/Fe{exe_path}",
        ]
        res = subprocess.run(cmd, cwd=str(build_dir), env=env, capture_output=True, text=True, timeout=30)
        assert res.returncode == 0, f"MSVC build failed:\n{res.stdout}\n{res.stderr}"
    elif clangxx:
        cmd = [clangxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-o", str(exe_path)]
        for inc in inc_flags:
            cmd.extend(["-I", inc])
        cmd.extend(sources)
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        assert res.returncode == 0, f"clang++ build failed:\n{res.stdout}\n{res.stderr}"
    else:
        raise RuntimeError("No C++ compiler found (g++, MSVC cl.exe, or clang++)")

    run_res = subprocess.run([str(exe_path)], capture_output=True, text=True, timeout=15)
    assert run_res.returncode == 0, f"Test execution failed:\n{run_res.stdout}\n{run_res.stderr}"
    return run_res.stdout


def test_firmware_unit_suite(tmp_path: Path) -> None:
    out = _compile_and_run(tmp_path)
    assert "ALL_ROVER_FW_UNIT_TESTS_PASSED" in out


if __name__ == "__main__":
    import tempfile

    with tempfile.TemporaryDirectory() as tmp:
        print(_compile_and_run(Path(tmp)), end="")
