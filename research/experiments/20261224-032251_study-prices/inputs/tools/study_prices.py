"""Recorded run: motor prices, parts cost of the reBot B601-RS and price of the motor sets on several price bases.   python tools/study_prices.py [tables]
Prices with the time of the check and the address: research/requirements/motor_prices.csv and bom_prices.csv (without shipping and tax). Yen to dollars: ECB, 23 December 2026.
`tables` writes the rows of the two price tables of the report from the same files."""
import csv
import sys

import exprec

Q = exprec.ROOT / "research/requirements"
P, B = Q / "motor_prices.csv", Q / "bom_prices.csv"
YEN = 172.73 / 1.0678          # yen a dollar
SPRING, BELTS, KIT = 40, 90, 1799      # dollars; the first two ASSUMED as in the report
NAME = {"shop": "shop", "maker": "Seeed", "aliexpress": "AliExpress", "old": "shop, earlier"}


def load():
    M, L = (list(csv.DictReader(open(f, encoding="utf-8"))) for f in (P, B))
    for r in M:
        r["usd"] = float(r["price"]) / (YEN if r["currency"] == "JPY" else 1)
    for r in L:
        r["sum"] = int(r["quantity"]) * float(r["unit_usd"])
    return M, L


def tables(M, L):
    when = lambda t: t[11:16] if "T" in t else "22 Dec."  # noqa: E731
    url = lambda a: f'#link("{a}")[#"{a.split("://")[1].removeprefix("www.")}"]'  # noqa: E731
    rows, last = [], None
    for r in M:
        k = (r["motor"], r["voltage"])
        yen = f"{int(r['price']):,} yen" if r["currency"] == "JPY" else ""
        rows.append(("table.hline(stroke: .3pt + luma(170)), " if last and k != last else "") + f"[{r['motor'] if k != last else ''}], [{r['voltage'] if k != last else ''}], [{NAME[r['source']]}], [{r['usd']:.0f}], [{yen}], [{when(r['checked_utc'])}], [{url(r['url'])}],")
        last = k
    own = {m["motor"].split()[-1]: m["usd"] for m in M if m["source"] == "aliexpress" and m["id"] in ("rs06", "rs00")}
    bom = [f"[{r['part']}], [{r['quantity']}], [{float(r['unit_usd']):,.0f}], [{r['sum']:,.0f}], [{when(r['checked_utc'])}], [{url(r['url'])}]," for r in L]
    out = exprec.ROOT / "research/report/v8/prices_rows.typ"
    out.write_text("// written by tools/study_prices.py tables; do not edit\n#let motor-rows = (\n" + "\n".join(rows) + "\n)\n#let bom-rows = (\n" + "\n".join(bom) + "\n)\n", encoding="utf-8", newline="\n")
    print(out, own)


if __name__ == "__main__":
    M, L = load()
    if sys.argv[1:] == ["tables"]:
        sys.exit(tables(M, L))
    with exprec.run("study-prices", question="What do the motors and parts of the arm cost, and what do the motor sets cost on several price bases?", inputs=[P, B, exprec.ROOT / "tools/study_prices.py"],
                    settings=dict(yen_per_dollar=YEN, spring=SPRING, belts=BELTS, kit=KIT)) as x:
        x.table("motors", {k: [r[k] for r in M] for k in ("motor", "voltage", "source", "usd", "checked_utc", "url")})
        x.table("parts", {k: [r[k] for r in L] for k in ("part", "quantity", "sum", "checked_utc", "url")})
        g = lambda i, s: [r["usd"] for r in M if r["id"] == i and r["source"] == s]  # noqa: E731
        ali = {i: min(g(i, "aliexpress")) for i in ("rs06", "rs00", "dm4340p_48", "dm4310_48", "dm8009p")}
        for i in dict.fromkeys(r["id"] for r in M):
            base = (g(i, "shop") or g(i, "maker") or [float("nan")])[0]
            print(f"{i:11s} shop {base:6.0f}  AliExpress " + ", ".join(f"{v:.0f} ({100 * (v / base - 1):+.0f} %)" for v in g(i, "aliexpress")))
        mot, rest, sup = (sum(r["sum"] for r in L if f(r["part"])) for f in (lambda p: p.startswith("Motor"), lambda p: not p.startswith(("Motor", "Power supply", "Mains")), lambda p: p.startswith(("Power supply", "Mains"))))
        for n, m in (("parts list", mot), ("AliExpress motors", 3 * ali["rs06"] + 4 * ali["rs00"])):
            print(f"{n}: motors {m:.0f}, other parts {rest:.0f}, sum {m + rest:.0f}, power supply {sup:.0f}, motors' share {100 * m / (m + rest):.0f} %")
        S = []
        for n, r6, r0, j4 in (("shops, 48 V", 210, 125, g("dm4340p_48", "shop")[0]), ("each motor at its lowest price, 48 V", ali["rs06"], ali["rs00"], g("dm4340p_48", "shop")[0]), ("AliExpress, 48 V low", ali["rs06"], ali["rs00"], ali["dm4340p_48"]),
                              ("AliExpress, 48 V high", ali["rs06"], ali["rs00"], max(g("dm4340p_48", "aliexpress"))), ("earlier: RS06 239, 24 V", 239, 125, 175), ("earlier RS06 239, 48 V", 239, 125, g("dm4340p_48", "shop")[0])):
            a = SPRING + (j4 - r0) + (r0 - r6)
            S.append((n, a, a + BELTS, a + r0, r6 - SPRING))
            print(f"{n:38s} set A {a:+5.0f}  set B {a + BELTS:+5.0f}  set A + seventh motor {a + r0:+5.0f}  break-even J4 motor {r6 - SPRING:.0f}")
        x.table("sets", {k: [s[i] for s in S] for i, k in enumerate(("basis", "set_a", "set_b", "set_a_seventh", "break_even_j4"))})
        n = (("dm8009p", 2), ("dm4340p_48", 2), ("dm4310_48", 3))
        print("OpenArm 2.0, seven motors of one arm: shops", sum(c * g(i, "shop")[0] for i, c in n), "AliExpress", round(sum(c * ali[i] for i, c in n)), "of", KIT and 6500 / 2)
        x.finding("Prices of one day, single pieces, without shipping and tax; sellers are not verified. Belts and spring ASSUMED.")
