"""Bundle dependency license texts from Cargo's already-resolved local sources.

This preserves upstream notices; the inventory is not a legal compatibility audit.
No dependency code is executed and nothing is downloaded by this script.
"""
import json
import pathlib
import shutil
import sys

metadata_path = pathlib.Path(sys.argv[1]).resolve()
destination = pathlib.Path(sys.argv[2]).resolve()
metadata = json.loads(metadata_path.read_text(encoding="utf-8-sig"))
members = set(metadata["workspace_members"])
root = pathlib.Path(__file__).resolve().parents[1]
destination.mkdir(parents=True, exist_ok=True)
inventory = []
for package in metadata["packages"]:
    if package["id"] in members:
        continue
    source = pathlib.Path(package["manifest_path"]).parent
    folder = destination / f"{package['name']}-{package['version']}"
    paths = set()
    for candidate in source.rglob("*"):
        if candidate.is_file() and candidate.name.upper().startswith(("LICENSE", "LICENCE", "COPYING", "NOTICE")):
            paths.add(candidate)
    # epaint stores the licenses and attribution alongside its fallback fonts
    # under names such as OFL.txt, UFL.txt and Hack-Regular.txt.
    if package["name"] == "epaint_default_fonts":
        paths.update((source / "fonts").glob("*.txt"))
    if package.get("license_file"):
        candidate = source / package["license_file"]
        if candidate.is_file():
            paths.add(candidate)
    copied = []
    for path in sorted(paths):
        relative = path.relative_to(source)
        target = folder / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, target)
        copied.append(relative.as_posix())
    # Some published crates (including lucide-icons) omit upstream notices.
    # Only include supplemental copies for the exact resolved version.
    supplement = root / "crates/chadfbt-app/third_party" / folder.name
    if package["name"] == "lucide-icons":
        for notice in ("LICENSE-rust", "LICENSE-lucide"):
            if not (supplement / notice).is_file():
                raise SystemExit(f"Missing {notice} for {folder.name}")
    for path in sorted(supplement.glob("LICENSE*")):
        folder.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, folder / path.name)
        copied.append(path.name)
    entry = {"name": package["name"], "version": package["version"],
             "license_expression": package.get("license"),
             "repository": package.get("repository"), "notices": copied}
    # Some workspace crates declare Apache-2.0 in Cargo.toml but omit the
    # workspace license file. Keep this shared text separate from notices.
    if "Apache-2.0" in (package.get("license") or ""):
        entry["shared_license_text"] = "LICENSE-APACHE"
    inventory.append(entry)
shutil.copyfile(root / "LICENSE-APACHE", destination / "LICENSE-APACHE")
(destination / "inventory.json").write_text(json.dumps(inventory, indent=2), encoding="utf-8")
print(f"Preserved license inventory for {len(inventory)} resolved packages.")
