"""Remove cells that a production flow marks don't-use (low-power isolation,
probe, diode, tap and fill cells) from a liberty file, so ABC maps logic only
to regular standard cells. Usage: filter_liberty.py in.lib out.lib"""
import re
import sys

DONT_USE = re.compile(r"lpflow|probe|diode|tap|fill|decap|conb|clkdly|dlygate|dlymetal")


def main(src: str, dst: str) -> None:
    text = open(src).read()
    out, i, removed = [], 0, 0
    pat = re.compile(r'\n(\s*)cell\s*\(\s*"?([A-Za-z0-9_]+)"?\s*\)\s*\{')
    while True:
        m = pat.search(text, i)
        if not m:
            out.append(text[i:])
            break
        out.append(text[i:m.start()])
        depth, j = 1, m.end()
        while depth:
            c = text[j]
            depth += (c == "{") - (c == "}")
            j += 1
        if DONT_USE.search(m.group(2)):
            removed += 1
        else:
            out.append(text[m.start():j])
        i = j
    open(dst, "w").write("".join(out))
    print(f"filtered liberty: removed {removed} don't-use cells")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
