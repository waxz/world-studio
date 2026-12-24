"""Recorded run: arms offered on AliExpress compared with other sellers and with the requirement of case 1.   python tools/study_market.py [tables]
Data with check times and addresses: research/requirements/aliexpress_arms.csv. Prices were read in the search lists; the versions behind them were not opened. Rates: ECB, 23 December 2026."""
import csv
import sys

import exprec

P = exprec.ROOT / "research/requirements/aliexpress_arms.csv"
EUR, YEN = 1.0678, 172.73 / 1.0678
NEED = (3.0, .65)              # case 1: 2 kg item + 1 kg gripper; reach, m
FR5_LOW = (177074, 266733)     # yen: cheapest and dearest of the listings "FR5" below 270,000 read at 10:28 UTC


def load():
    R = list(csv.DictReader(open(P, encoding="utf-8")))
    for r in R:
        r["ali"] = float(r["ali_jpy"]) / YEN
        r["ref"] = float(r["ref_price"]) * (EUR if r["ref_currency"] == "EUR" else 1) if r["ref_price"] else None
        r["ok"] = float(r["payload_kg"]) >= NEED[0] and float(r["reach_m"]) >= NEED[1]
    return R


def tables(R):
    link = lambda a, t: f'#link("{a}")[{t}]'  # noqa: E731
    short = lambda a: '#"' + a.split("://")[1].removeprefix("www.").removeprefix("ja.") .split("?")[0] + '"'  # noqa: E731
    day = lambda d: {"2026-12-24": "24 Dec.", "2026-12-23": "23 Dec.", "2026-08-18": "18 Aug.", "2026-07": "July"}.get(d, d)  # noqa: E731
    price = [f"[{r['name']}], [{r['ali']:,.0f}], [{r['ali_sold'] or '–'}], [{r['ali_checked_utc'][11:16]}], [{link(r['ali_item'], short(r['ali_item']))}], " + (f"[{r['ref']:,.0f}], [{day(r['ref_date'])}], [{link(r['ref_url'], short(r['ref_url']).split('/')[0].replace('wiki.', '') + chr(34))}]," if r["ref"] else "[not found], [], [],") for r in R]
    cap = [f"[{r['name']}], [{r['joints']}], [{r['payload_kg']}], [{r['reach_m']}], [{r['mass_kg']}], [{r['repeatability_mm'] or '–'}], [{r['drive']}], [{'*yes*' if r['ok'] else 'no'}]," for r in R]
    soft = [f"[{r['name']}], [{r['open_design']}], [" + (link(r["python_url"], r["python_licence"]) if r["python_url"] else r["python_licence"]) + f"], [{r['ros2']}], [{r['lerobot_main']}], [{r['joint_torque']}]," for r in R]
    out = exprec.ROOT / "research/report/v8/market_rows.typ"
    out.write_text("// written by tools/study_market.py tables; do not edit\n" + "".join(f"#let {n} = (\n" + "\n".join(v) + "\n)\n" for n, v in (("price-rows", price), ("cap-rows", cap), ("soft-rows", soft))), encoding="utf-8", newline="\n")
    print(out)


if __name__ == "__main__":
    R = load()
    if sys.argv[1:] == ["tables"]:
        sys.exit(tables(R))
    with exprec.run("study-market", question="Which arms are offered on AliExpress, at which price, and do they satisfy case 1?", inputs=[P, exprec.ROOT / "tools/study_market.py"], settings=dict(eur=EUR, yen=YEN, need=NEED)) as x:
        x.table("arms", {k: [r[k] for r in R] for k in ("name", "ali", "ref", "payload_kg", "reach_m", "mass_kg", "ok")})
        for r in R:
            k = r["ref"] or r["ali"]
            print(f"{r['name']:36s} AliExpress {r['ali']:7,.0f}  other {r['ref'] or 0:7,.0f}  ratio {r['ali'] / r['ref'] if r['ref'] else 0:4.2f}  $ per kg of payload {k / float(r['payload_kg']):6,.0f}  payload/own mass {float(r['payload_kg']) / float(r['mass_kg']):.2f}  case 1 {r['ok']}")
        print("FR5 listings below 270,000 yen: $", [round(v / YEN) for v in FR5_LOW], "= share of the reseller price", [round(v / YEN / (4900 * EUR), 2) for v in FR5_LOW])
        x.finding("Search-list prices of one day; versions, completeness and sellers not verified.")
