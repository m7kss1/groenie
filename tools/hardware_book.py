"""Generate an editable purchase list and blank workshop records from the kit CSVs."""

import csv

import xlsxwriter

from groenie import ROOT
from groenie.model import OUT

HW = ROOT / "hardware"


def read(path):
    with path.open(newline="") as stream:
        return list(csv.reader(stream))


def sheet(book, title, caption, labels, widths):
    page = book.add_worksheet(title)
    page.hide_gridlines(2)
    page.set_landscape()
    page.fit_to_pages(1, 0)
    page.repeat_rows(0, 2)
    page.freeze_panes(3, 2)
    page.set_row(0, 34)
    page.set_row(1, 30)
    page.set_row(2, 34)
    base = {"bold": True, "valign": "vcenter", "indent": 1}
    dark = book.add_format(base | {"font_size": 16, "font_color": "white", "bg_color": "#174537"})
    note = book.add_format(
        {"font_color": "#174537", "valign": "vcenter", "indent": 1, "text_wrap": True}
    )
    header = book.add_format(
        base | {"bg_color": "#D7EF63", "text_wrap": True, "font_color": "#173B2E"}
    )
    page.merge_range(0, 0, 0, len(labels) - 1, "Groenie   /   " + title, dark)
    page.merge_range(1, 0, 1, len(labels) - 1, caption, note)
    for i, (label, width) in enumerate(zip(labels, widths, strict=True)):
        page.set_column(i, i, width)
        page.write(2, i, label.replace("_", " "), header)
    return page


def build():
    with xlsxwriter.Workbook(OUT / "Groenie-build.xlsx") as book:
        style = {
            "valign": "vcenter",
            "text_wrap": True,
            "font_size": 10,
            "font_color": "#154235",
            "bottom": 1,
            "bottom_color": "#DCE7DF",
        }
        text = book.add_format(style)
        entry = book.add_format(style | {"bg_color": "#EEF6FB", "font_color": "#13569E"})
        euro = book.add_format(style | {"num_format": '"€"0.00'})
        price = book.add_format(
            style | {"num_format": '"€"0.00', "bg_color": "#EEF6FB", "font_color": "#13569E"}
        )
        page = sheet(
            book,
            "Order",
            "Edit blue cells. Use either the kit or both fallback items. Excludes VAT and shipping. Blank prices require quotes. Filter by stage before ordering.",
            [
                "Stage",
                "Item",
                "Plan",
                "Unit",
                "Buy qty",
                "EUR each",
                "Known cost",
                "Supplier",
                "Part or specification",
                "Use",
            ],
            [14, 29, 8, 11, 9, 11, 12, 12, 30, 51],
        )
        bom = read(HW / "BOM.csv")[1:]
        page.autofilter(2, 0, len(bom) + 2, 9)
        page.data_validation(
            3, 4, len(bom) + 2, 4, {"validate": "integer", "criteria": ">=", "value": 0}
        )
        total, missing = 0, 0
        for i, (stage, item, qty, unit, part, cost, url, use) in enumerate(bom, 3):
            page.set_row(i, 55)
            row = i + 1
            buy = int(qty) if stage == "01 Fit" else 0
            value = float(cost) if cost else None
            page.write_row(i, 0, [stage, item, int(qty), unit], text)
            page.write(i, 4, buy, entry)
            page.write(i, 5, value, price)
            known = buy * value if value is not None else ""
            page.write_formula(i, 6, f'=IF(ISNUMBER(F{row}),E{row}*F{row},"")', euro, known)
            page.write_url(i, 7, url, string="Search" if "amazon.nl" in url else "Open")
            page.write_row(i, 8, [part, use], text)
            total += known or 0
            missing += int(buy > 0 and value is None)
        end = len(bom) + 3
        page.set_row(end, 32)
        page.merge_range(end, 0, end, 3, "Selected lines missing prices", text)
        page.write_formula(end, 4, f'=COUNTIFS(E4:E{end},">0",F4:F{end},"")', entry, missing)
        page.write(end, 5, "Priced only", text)
        page.write_formula(end, 6, f"=SUM(G4:G{end})", euro, total)
        page.merge_range(end, 7, end, 9, "All selected rows count, including hidden rows.", text)
        for title, filename, caption, widths in [
            (
                "Print",
                OUT / "print-plan.csv",
                "Keep the six left leg parts if they pass. The plate layouts and individual STLs are alternatives.",
                [18, 28, 12, 24, 12, 12, 15],
            ),
            (
                "Screws",
                OUT / "fasteners.csv",
                "Trial stacks in mm. Check the real head, projection and thread engagement before assembly. Maximum horn projection is 3.0 mm.",
                [7, 19, 12, 8, 13, 10, 14, 15, 12, 13, 14, 17],
            ),
            (
                "Harness",
                OUT / "loom.csv",
                "CAD chords are straight reference distances. Measure real routes before cutting.",
                [7, 11, 23, 11, 14, 12, 12, 16, 16, 15, 19, 16],
            ),
            (
                "Checks",
                HW / "acceptance.csv",
                "Physical checks are pending. Enter measurements on a working copy and save the raw logs separately.",
                [10, 36, 64, 22],
            ),
            (
                "Wiring",
                HW / "wiring.csv",
                "SENS lines belong to the separate USB sensor fixture. Disconnect motors for this test.",
                [24, 36, 40, 67],
            ),
        ]:
            labels, *rows = read(filename)
            tab = sheet(book, title, caption, labels, widths)
            tab.autofilter(2, 0, len(rows) + 2, len(labels) - 1)
            for i, values in enumerate(rows, 3):
                tab.set_row(i, 42 if title in ("Checks", "Wiring") else 26)
                for j, (key, value) in enumerate(zip(labels, values, strict=True)):
                    if value and (
                        key.endswith("_mm") or key in ("quantity", "installed", "qty", "ID")
                    ):
                        value = float(value)
                    tab.write(
                        i,
                        j,
                        value if value != "" else None,
                        entry if value == "" or key in ("physical_check", "State") else text,
                    )


if __name__ == "__main__":
    build()
