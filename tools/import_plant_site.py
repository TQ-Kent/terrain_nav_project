#!/usr/bin/env python3
"""Copy the plant-site art out of Final_map.zip into unity_project/Assets/PlantSite (not in git: third-party art).

    python3 tools/import_plant_site.py [Final_map.zip]
Then in Unity: TerrainNav > Build Plant Yard (3 robots).
"""
import pathlib
import sys
import zipfile

ROOT = pathlib.Path(__file__).resolve().parent.parent


def main():
    archive = sys.argv[1] if len(sys.argv) > 1 else ROOT / 'Final_map.zip'
    out = ROOT / 'unity_project/Assets/PlantSite'
    names = (ROOT / 'tools/plant_site_assets.txt').read_text().splitlines()
    with zipfile.ZipFile(archive) as z:
        for name in names:
            for suffix in ('', '.meta'):   # .meta keeps the GUIDs the scene refers to
                target = out / (name + suffix)
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(z.read('Assets/' + name + suffix))
    print(f'{len(names)} assets -> {out}')


if __name__ == '__main__':
    main()
