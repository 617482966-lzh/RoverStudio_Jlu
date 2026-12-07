"""Classify known documentation and diagnostic files without deleting data.

Run without --apply to preview. Existing archives, sources, repositories,
environments, build trees and unknown files are never traversed or moved.
"""
import argparse
from datetime import datetime, timedelta, timezone
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DOCS = {
    "CAN_SDO反馈协议.md": "docs/protocols/CAN_SDO反馈协议.md",
    "CHASSIS_GUI_README.md": "docs/guides/CHASSIS_GUI_README.md",
    "当前可读数据清单.md": "docs/reference/当前可读数据清单.md",
    "CAN_PDO反馈协议.md": "docs/archive/CAN_PDO反馈协议_根目录历史版.md",
    "car/CAN_PDO反馈协议.md": "docs/archive/CAN_PDO反馈协议_固件历史版.md",
    "CHASSIS_INTERFACE_NOTES.md": "docs/archive/CHASSIS_INTERFACE_NOTES_20261205.md",
}


def contained(relative):
    path = ROOT / relative
    if not path.resolve().is_relative_to(ROOT):
        raise ValueError(f"Path escapes project: {relative}")
    return path


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def plan(date):
    result = [(src, dst) for src, dst in DOCS.items() if contained(src).is_file()]
    for path in sorted((ROOT / "diagnostics").iterdir()):
        if not path.is_file() or path.is_symlink():
            continue
        name = path.name
        if name.startswith("feedback"):
            folder = f"runs/{date}/feedback"
        elif name.startswith("motion") or name == "legacy_workspace_redirect.json":
            folder = f"runs/{date}/motion"
        elif name.endswith(".png"):
            folder = f"previews/{date}"
        elif name.startswith("compact"):
            folder = f"archive/{date}/compact"
        elif name.startswith("sdo"):
            folder = f"archive/{date}/sdo"
        elif name.startswith(("com9_", "ch9102_", "chassis_send_", "firmware_serial_")):
            folder = f"archive/{date}/serial"
        else:
            continue
        result.append((f"diagnostics/{name}", f"diagnostics/{folder}/{name}"))
    for src, dst in result:
        if contained(src).is_symlink():
            raise ValueError(f"Refusing symlink: {src}")
        if contained(dst).exists():
            raise FileExistsError(f"Destination exists; no files moved: {dst}")
    return result


def update_current_references(moves):
    # Preserve historical records and evidence JSON byte-for-byte.
    current = [ROOT / "README.md", ROOT / "CODEX_HANDOFF.md"]
    current += [ROOT / dst for _, dst in moves if dst.startswith(
        ("docs/protocols/", "docs/guides/", "docs/reference/"))]
    for path in current:
        before = path.read_bytes()
        content = before.decode("utf-8")
        for src, dst in sorted(moves, key=lambda item: -len(item[0])):
            content = content.replace(src, dst)
        after = content.encode("utf-8")
        if after != before:
            path.write_bytes(after)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--date", default=datetime.now(
        timezone(timedelta(hours=8))).date().isoformat())
    parser.add_argument("--apply", action="store_true")
    parser.add_argument("--verify", metavar="MANIFEST")
    args = parser.parse_args()
    datetime.strptime(args.date, "%Y-%m-%d")
    if args.verify:
        manifest = json.loads(contained(args.verify).read_text(encoding="utf-8"))
        for item in manifest["moves"]:
            path = contained(item["destination"])
            if not path.is_file() or digest(path) != item["sha256_after"]:
                raise ValueError(f"Integrity mismatch: {item['destination']}")
        print(f"Verified {len(manifest['moves'])} archived files.")
        return
    moves = plan(args.date)
    for src, dst in moves:
        print(json.dumps({"source": src, "destination": dst}))
    print(f"{'APPLY' if args.apply else 'PREVIEW'}: {len(moves)} files; no deletions.")
    if not args.apply or not moves:
        return
    report_dir = contained("diagnostics/manifests")
    report_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone(timedelta(hours=8))).strftime("%Y%m%d-%H%M%S-%f")
    report = report_dir / f"organization-{stamp}.json"
    manifest = {"root": str(ROOT), "date": args.date, "status": "in_progress", "moves": []}

    def save():
        report.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    save()
    try:
        for src, dst in moves:
            source, destination = contained(src), contained(dst)
            item = {"source": src, "destination": dst, "bytes_before": source.stat().st_size,
                    "sha256_before": digest(source)}
            destination.parent.mkdir(parents=True, exist_ok=True)
            if destination.exists():
                raise FileExistsError(dst)
            source.rename(destination)
            item["sha256_after"] = digest(destination)
            manifest["moves"].append(item)
            save()
            if item["sha256_before"] != item["sha256_after"]:
                raise ValueError(f"Move integrity mismatch: {dst}")
        update_current_references(moves)
        for item in manifest["moves"]:
            item["sha256_after"] = digest(contained(item["destination"]))
            item["reference_text_updated"] = item["sha256_after"] != item["sha256_before"]
        manifest["status"] = "complete"
        save()
    except Exception as error:
        manifest["status"] = "failed"
        manifest["error"] = str(error)
        save()
        raise
    print(f"Manifest: {report.relative_to(ROOT).as_posix()}")


if __name__ == "__main__":
    main()
