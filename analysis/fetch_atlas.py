"""Reproduce the checked-in SLDEM2015 window without a GIS dependency."""
import argparse
import hashlib
import pathlib
import urllib.request

ROOT = pathlib.Path(__file__).resolve().parents[1]
URL = ("https://pds-geosciences.wustl.edu/lro/lro-l-lola-3-rdr-v1/lrolol_1xxx/"
       "data/sldem2015/tiles/float_img/sldem2015_512_30n_60n_000_045_float.img")
PITCH = 23040 * 4
ROW, COL, WIDTH, HEIGHT = 5882, 21327, 1281, 769
SHA = "ceaa8e00ce29bd367c438ab45dba8edb8a7c2feb65a4e2abec21516864884fe7"


def fetch():
    start = ROW * PITCH
    count = HEIGHT * PITCH
    span = f"{start}-{start+count-1}"
    request = urllib.request.Request(URL, headers={"Range": f"bytes={span}"})
    with urllib.request.urlopen(request, timeout=150) as response:
        if response.headers.get("Content-Range") != f"bytes {span}/1415577600":
            raise ValueError("PDS server did not return the requested row strip")
        return response.read(count)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--strip", type=pathlib.Path, help="cached full-width PDS rows")
    parser.add_argument("--first-row", type=int, default=ROW, help="first row of cached strip")
    args = parser.parse_args()
    if args.strip:
        with args.strip.open("rb") as source:
            source.seek((ROW - args.first_row) * PITCH)
            rows = source.read(HEIGHT * PITCH)
    else:
        rows = fetch()
    data = b"".join(rows[i + COL*4:i + (COL+WIDTH)*4] for i in range(0, HEIGHT*PITCH, PITCH))
    if hashlib.sha256(data).hexdigest() != SHA:
        raise ValueError("Atlas elevation checksum mismatch")
    dest = ROOT / "data" / "atlas.f32"
    dest.parent.mkdir(exist_ok=True)
    dest.write_bytes(data)
    print(dest, len(data), SHA)
