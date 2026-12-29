"""python -m robotnode.assets list | build [DIR] | show NAME [key=value ...]: robotnode/assets/library.py."""

import sys

from robotnode.assets.library import CATALOG, LIBRARY, build, found, generate, load_urdf_asset


def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    cmd = argv[0] if argv else "list"
    if cmd == "list":
        for name, e in {**CATALOG, **found()}.items():
            print(f"{name:20s} {e['category']:10s} {e['kind']:14s} {e['description']}")
        return 0
    if cmd == "build":
        files = build(argv[1] if len(argv) > 1 else LIBRARY)
        print(f"{len(files)} files written in {files[-1].parent}")
        return 0
    if cmd == "show" and len(argv) > 1:
        over = {}
        for kv in argv[2:]:
            k, _, v = kv.partition("=")
            try:
                over[k] = float(v)
            except ValueError:
                over[k] = v
        own = found().get(argv[1], {}).get("file") or (argv[1] if argv[1].endswith(".urdf") else None)
        a = load_urdf_asset(own) if own else generate(argv[1], over)
        print(f"{argv[1]}: {a['kind']} ({a['category']}), {len(a['parts'])} parts")
        print("params:", a["params"])
        for s in a["sensors"]:
            print(f"sensor {s['kind']}: {len(s['beams'])} beams, first {s['beams'][0]}")
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main())
