import argparse
import os
from pathlib import Path, PurePosixPath
import stat
import sys
import time

import paramiko

EXCLUDED_DIRS = {".git", "__pycache__", "build", "install", "log", ".pytest_cache", "node_modules", ".venv", "venv"}
TEXT_UNIX_SUFFIXES = {".sh", ".desktop", ".yaml", ".yml", ".py", ".launch.py", ".urdf", ".xacro"}


def find_default_ssh_key() -> str | None:
    ssh_dir = Path.home() / ".ssh"
    for name in ("id_ed25519", "id_rsa"):
        candidate = ssh_dir / name
        if candidate.is_file():
            return str(candidate)
    return None


def connect_ssh(host: str, user: str, password: str | None, timeout_s: float) -> paramiko.SSHClient:
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    key_file = find_default_ssh_key()
    client.connect(
        hostname=host,
        username=user,
        password=password,
        key_filename=key_file,
        timeout=timeout_s,
    )
    return client


def run_remote(client: paramiko.SSHClient, cmd: str, timeout: float = 300.0) -> tuple[int, str, str]:
    _, stdout, stderr = client.exec_command(cmd, timeout=timeout)
    exit_code = stdout.channel.recv_exit_status()
    out_text = stdout.read().decode("utf-8", errors="replace").strip()
    err_text = stderr.read().decode("utf-8", errors="replace").strip()
    return exit_code, out_text, err_text


def ensure_remote_dir(sftp: paramiko.SFTPClient, remote_dir: PurePosixPath) -> None:
    parts = remote_dir.parts
    current = PurePosixPath("/")
    for part in parts[1:]:
        current = current / part
        try:
            sftp.stat(str(current))
        except FileNotFoundError:
            sftp.mkdir(str(current))


def upload_project_tree(sftp: paramiko.SFTPClient, local_root: Path, remote_root: PurePosixPath) -> int:
    ensure_remote_dir(sftp, remote_root)
    uploaded = 0
    for root_str, dirs, files in os.walk(local_root):
        dirs[:] = [d for d in dirs if d not in EXCLUDED_DIRS]
        rel_dir = Path(root_str).relative_to(local_root)
        target_dir = remote_root if str(rel_dir) == "." else remote_root / PurePosixPath(*rel_dir.parts)
        ensure_remote_dir(sftp, target_dir)

        for fname in files:
            if fname.endswith((".pyc", ".pyo")):
                continue
            local_file = Path(root_str) / fname
            remote_file = target_dir / fname
            if local_file.suffix.lower() in (".sh", ".desktop"):
                raw = local_file.read_bytes().replace(b"\r\n", b"\n")
                with sftp.open(str(remote_file), "wb") as rf:
                    rf.write(raw)
                sftp.chmod(str(remote_file), stat.S_IRWXU | stat.S_IRGRP | stat.S_IXGRP | stat.S_IROTH | stat.S_IXOTH)
            else:
                sftp.put(str(local_file), str(remote_file))
            uploaded += 1
    return uploaded


def stop_mecanum_services(client: paramiko.SSHClient) -> str:
    stop_cmd = (
        "systemctl --user stop mecanum-dashboard.service mecanum-rover.service rover-dashboard.service 2>/dev/null || true; "
        "sudo -n systemctl stop mecanum-dashboard.service mecanum-rover.service rover-dashboard.service 2>/dev/null || true; "
        "pkill -f 'web_telemetry_server.py' 2>/dev/null || true; "
        "pkill -f 'mecanum_rover' 2>/dev/null || true"
    )
    _, out, _ = run_remote(client, stop_cmd, timeout=20.0)
    return out


def sync_and_deploy(
    host: str,
    user: str,
    password: str | None,
    wait_online_s: int = 0,
) -> int:
    if host == "192.168.0.112":
        raise ValueError("Refusing to touch physical kiosk 192.168.0.112")

    local_root = Path(__file__).resolve().parent.parent
    remote_root = PurePosixPath(f"/home/{user}/rover2wd_project")

    deadline = time.monotonic() + max(0, wait_online_s)
    client: paramiko.SSHClient | None = None
    last_err: Exception | None = None

    while True:
        try:
            client = connect_ssh(host, user, password, timeout_s=8.0)
            break
        except Exception as exc:
            last_err = exc
            if time.monotonic() >= deadline:
                print(f"Ubuntu host {host} unreachable ({last_err}). Re-run with --wait 300 when host comes online.")
                return 1
            time.sleep(5.0)

    assert client is not None
    try:
        stop_mecanum_services(client)
        sftp = client.open_sftp()
        try:
            count = upload_project_tree(sftp, local_root, remote_root)
        finally:
            sftp.close()
        print(f"Synced {count} files to {user}@{host}:{remote_root}")

        build_cmd = (
            "bash -lc '"
            "for f in /opt/ros/*/setup.bash; do [ -f \"$f\" ] && source \"$f\" && break; done; "
            f"cd {remote_root}/ros2_ws && "
            "if command -v colcon >/dev/null 2>&1; then colcon build --symlink-install; else echo \"colcon not installed\"; fi'"
        )
        code, out, err = run_remote(client, build_cmd, timeout=600.0)
        if out:
            print(out)
        if code != 0:
            print(f"colcon build warning/error ({code}): {err}", file=sys.stderr)

        install_cmd = f"bash {remote_root}/scripts/install_linux_desktop.sh"
        code2, out2, err2 = run_remote(client, install_cmd, timeout=30.0)
        if out2:
            print(out2)
        if code2 != 0:
            print(f"Desktop install error ({code2}): {err2}", file=sys.stderr)
            return code2
        return 0
    finally:
        client.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Sync rover2wd_project to Ubuntu host 192.168.0.111")
    parser.add_argument("--host", default="192.168.0.111")
    parser.add_argument("--user", default="ayush")
    parser.add_argument("--password", default=os.environ.get("SSH_PASSWORD"))
    parser.add_argument("--wait", type=int, default=0, help="Seconds to wait for Ubuntu host to come online")
    args = parser.parse_args()
    sys.exit(sync_and_deploy(args.host, args.user, args.password, args.wait))


if __name__ == "__main__":
    main()
