"""Recorded run: motor prices, parts cost of the reBot B601-RS and price of the motor sets on several price bases.   python tools/study_prices.py
Prices: research/requirements/motor_prices.csv (shops, the maker's parts list, AliExpress Japan on 24 December 2026, without shipping). Yen to dollars: ECB, 23 December 2026."""
import csv

import exprec

P = exprec.ROOT / "research/requirements/motor_prices.csv"
YEN = 172.73 / 1.0678          # yen a dollar
SPRING, BELTS, KIT = 40, 90, 1799      # dollars; the first two ASSUMED as in the report
# the maker's parts list, dollars; machined and printed parts: only given for the sister arm B601-DM ("average"); screws and cables: no price given
PARTS = {"boards": 15 + 15, "bearings": 3 * 13 + 12, "rail, sliders, gear, pad": 23 + 2 * 10 + 44 + 10, "machined parts (B601-DM)": 250, "printed parts (B601-DM)": 50, "power supply": 69.5 + 4.49 + 9.99 + .99 + 1.98 + 8.99 + .37 + .36 + .32}
num = lambda s: float(s) if s else float("nan")  # noqa: E731

if __name__ == "__main__":
    with exprec.run("study-prices", question="What do the motors and parts of the arm cost, and what do the motor sets cost on several price bases?", inputs=[P, exprec.ROOT / "tools/study_prices.py"],
                    settings=dict(yen_per_dollar=YEN, spring=SPRING, belts=BELTS, kit=KIT, parts=PARTS)) as x:
        M = {r["id"]: r for r in csv.DictReader(open(P, encoding="utf-8"))}
        lo, hi = ({k: num(r[c]) / YEN for k, r in M.items()} for c in ("ali_jpy_low", "ali_jpy_high"))
        x.table("motors", dict(motor=[r["motor"] for r in M.values()], voltage=[r["voltage"] for r in M.values()], report=[num(r["report_usd"]) for r in M.values()], maker=[num(r["maker_bom_usd"]) for r in M.values()], ali_low=list(lo.values()), ali_high=list(hi.values())))
        for k in M:
            print(f"{M[k]['motor']:32s} {M[k]['voltage']:8s} report {M[k]['report_usd'] or '-':>6} maker {M[k]['maker_bom_usd'] or '-':>4} AliExpress {lo[k]:6.0f} to {hi[k]:6.0f}")
        rows = []
        for n, a, b in (("maker's parts list", 210, 125), ("AliExpress", lo["rs06"], lo["rs00"])):
            for k, v in {"motors: 3 RS06, 4 RS00": 3 * a + 4 * b, **PARTS}.items():
                rows.append((n, k, v))
            t = sum(r[2] for r in rows if r[0] == n)
            w = t - PARTS["power supply"]
            print(f"{n}: motors {3 * a + 4 * b:.0f}, all {t:.0f}, without power supply {w:.0f}, motors' share {100 * (3 * a + 4 * b) / w:.0f} %")
        x.table("parts", dict(basis=[r[0] for r in rows], part=[r[1] for r in rows], usd=[r[2] for r in rows]))
        S = []
        for n, r6, r0, j4 in (("report, 24 V", 239, 125, 175), ("shops, 48 V low", 239, 125, lo["dm4340p_48"]), ("shops, 48 V high", 239, 125, hi["dm4340p_48"]), ("maker's list, 24 V", 210, 125, 175), ("maker's list, 48 V low", 210, 125, lo["dm4340p_48"]), ("maker's list, 48 V high", 210, 125, hi["dm4340p_48"]),
                              ("AliExpress, 48 V low", lo["rs06"], lo["rs00"], lo["dm4340p_48"]), ("AliExpress, 48 V high", lo["rs06"], lo["rs00"], hi["dm4340p_48"])):
            a = SPRING + (j4 - r0) + (r0 - r6)
            S.append((n, a, a + BELTS, a + r0, r6 - SPRING))
            print(f"{n:26s} set A {a:+5.0f}  set B {a + BELTS:+5.0f}  set A + seventh motor {a + r0:+5.0f}  break-even price of the J4 motor {r6 - SPRING:.0f}")
        x.table("sets", {k: [s[i] for s in S] for i, k in enumerate(("basis", "set_a", "set_b", "set_a_seventh", "break_even_j4"))})
        d = [sum(n * p[k] for k, n in (("dm8009p", 2), ("dm4340p_24", 2), ("dm4310_48", 3))) for p in ({k: num(r["report_usd"]) for k, r in M.items()}, lo)]
        print("OpenArm 2.0, seven motors of one arm:", [round(q) for q in d], "of", 6500 / 2)
        x.finding("Prices of one day, one country, single pieces, without shipping; sellers are not verified. Belts and spring ASSUMED.")
