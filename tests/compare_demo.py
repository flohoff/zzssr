"""Compare ssrzdump -v output with the SSRZ Python demonstrator.

The demonstrator is a separate (AGPL) project that ships a sample stream and its
decoded text output. Only that text output is read here; none of its code is
used.

usage: compare_demo.py ssrzdump sample.ssz sample_ssr.txt

Records are matched per message type, satellite (or grid/component) and time
tag. A value passes if it agrees to within the rounding of the demo's text.
"""

import collections
import math
import re
import subprocess
import sys


def number(text):
    """(value, tolerance) of a printed number; n/a becomes NaN."""
    if text in ("n/a", "nan"):
        return math.nan, 0.0
    decimals = len(text.split(".")[1]) if "." in text else 0
    return float(text), 0.51 * 10 ** -decimals


def parse_demo(path):
    """key -> list of field dicts, in order of appearance."""
    records = collections.defaultdict(list)
    kind = None
    grid = None
    with open(path, encoding="latin-1") as f:
        for line in f:
            head = re.match(r"### SSRZ - 4090\.7\.(\d+) ", line)
            if head:
                kind = int(head.group(1))
                continue
            w = line.split()
            if not w:
                continue
            timed = re.match(r"\d+\.0$", w[0]) is not None
            if kind == 1 and timed:
                records[1, w[1], int(float(w[0]))].append(
                    {"clock0": number(w[2])})
            elif kind == 2 and timed:
                r = {"iod": number(w[2]), "clock0": number(w[3])}
                for i in range(3):
                    r["orbit%d" % i] = number(w[5 + i])
                # then groups of: signal, code bias, phase bias, indicator
                for i in range(11, len(w) - 3, 4):
                    sig, cb, pb, odi = w[i:i + 4]
                    # The demo names the GLONASS signals of mask bits 2 and 3
                    # "2C" and "2P"; the spec table says 2P and 2C, and the
                    # biases reported by the reference converter agree with the spec.
                    if w[1].startswith("R"):
                        sig = {"2C": "2P", "2P": "2C"}.get(sig, sig)
                    if cb != "n/a":
                        r["cb." + sig] = number(cb)
                    if pb != "n/a":
                        r["pb." + sig] = number(pb)
                        r["odi." + sig] = number(odi)
                records[2, w[1], int(float(w[0]))].append(r)
            elif kind == 3 and timed:
                key = (3, w[3], int(float(w[0])), int(w[1]))
                records[key].append(
                    {str(i): number(v) for i, v in enumerate(w[5:])})
            elif kind == 4 and timed:
                comp = "dwt".index(w[3])
                key = (4, comp, int(float(w[0])), int(w[1]))
                records[key].append(
                    {str(i): number(v) for i, v in enumerate(w[5:])})
            elif kind == 5 and timed:
                records[5, w[1], int(float(w[0]))].append(
                    {str(i): number(v) for i, v in enumerate(w[2:])})
            elif kind == 6 and line.startswith("C0[TECU]"):
                value = line.split("[")[-1].split("]")[0]
                records[6,].append({"0": number(value.strip())})
            elif kind == 7 and timed:
                comp = {"d": 0, "w": 1, "t": 2, "m": 3}[w[1]]
                records[7, comp, int(float(w[0]))].append(
                    {str(i): number(v) for i, v in enumerate(w[2:])})
            elif kind == 9 and line.startswith("GPS time of the week"):
                records[9,].append({"seconds": number(w[-1])})
            elif kind == 13:
                m = re.match(r"\s*Grid ID:\s*(\d+)", line)
                if m:
                    grid = int(m.group(1))
                elif len(w) == 4 and w[0].isdigit():
                    records[13, grid, int(w[0])].append(
                        {"lat": number(w[1]), "lon": number(w[2]),
                         "height": number(w[3])})
    return records


def parse_dump(lines):
    records = collections.defaultdict(list)
    for line in lines:
        w = line.split()
        kind = int(w[0][2:])
        kv = dict(x.split("=", 1) for x in w[1:] if "=" in x)
        names = [x for x in w[1:] if "=" not in x]
        values = lambda k: [float(x) for x in kv[k].split(",") if x]
        if kind in (1, 2):
            r = {"clock%d" % i: v for i, v in enumerate(values("clock"))}
            if kind == 2:
                r["iod"] = float(kv["iod"])
                r.update({"orbit%d" % i: v
                          for i, v in enumerate(values("orbit"))})
                for k, v in kv.items():
                    if k.startswith("cb."):
                        r[k] = float(v)
                    elif k.startswith("pb."):
                        value, odi = v.split(",")
                        r[k] = float(value)
                        r["odi." + k[3:]] = float(odi)
            key = (kind, names[0], int(kv["t"]))
        elif kind == 3:
            key = (3, names[0], int(kv["t"]), int(kv["grid"]))
            r = {str(i): v for i, v in enumerate(values("tecu"))}
        elif kind == 4:
            key = (4, int(kv["comp"]), int(kv["t"]), int(kv["grid"]))
            r = {str(i): v for i, v in enumerate(values("scale"))}
        elif kind == 5:
            key = (5, names[0], int(kv["t"]))
            r = {str(i): v for i, v in enumerate(values("coef"))}
        elif kind == 6:
            key = (6,)
            r = {str(i): v for i, v in enumerate(values("coef"))}
        elif kind == 7:
            key = (7, int(kv["comp"]), int(kv["t"]))
            r = {str(i): v for i, v in enumerate(values("coef"))}
        elif kind == 9:
            key = (9,)
            r = {"seconds": float(kv["seconds"])}
        elif kind == 13:
            key = (13, int(kv["grid"]), int(kv["point"]))
            r = dict(zip(("lat", "lon", "height"), values("llh")))
        else:
            continue
        records[key].append(r)
    return records


def main():
    dumper, sample, reference = sys.argv[1:4]
    out = subprocess.run([dumper, "-v", sample], check=True, text=True,
                         capture_output=True).stdout
    ours = parse_dump(out.splitlines())
    demo = parse_demo(reference)

    compared = collections.Counter()
    failures = []
    for key, expected in demo.items():
        got = ours.get(key, [])
        if len(key) == 1:
            # records without time tag: the demo starts at the first satellite
            # group message, so we may have some earlier ones
            got = got[-len(expected):]
        # Messages preceding the first metadata cannot be decoded, so align the
        # two sequences at their ends.
        if len(got) > len(expected):
            failures.append("%s: %d records, demo has %d"
                            % (key, len(got), len(expected)))
            continue
        for want, have in zip(expected[len(expected) - len(got):], got):
            for field, (value, tolerance) in want.items():
                actual = have.get(field, math.nan)
                if math.isnan(value) and math.isnan(actual):
                    continue
                compared[key[0]] += 1
                if not abs(actual - value) <= tolerance + 1e-12:
                    failures.append("%s %s: %r, demo %r"
                                    % (key, field, actual, value))
    for key in ours:
        if key not in demo:
            failures.append("%s: not in demo output" % (key,))

    for kind in sorted(compared):
        print("ZM%03d %7d values compared" % (kind, compared[kind]))
    missing = {1, 2, 3, 4, 5, 6, 7, 9, 13} - set(compared)
    if missing:
        failures.append("nothing compared for message types %s" % missing)
    print("%d differences" % len(failures))
    for text in failures[:40]:
        print(" ", text)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
