"""Loose XL330 fit tools. Dimensions in mm, flat side at Z=0."""

from .frame import HORN_PADS, PADS, PLATE, box, tube


def case_sample(flush):
    # Centre of the case is 7.5 mm below the shaft.
    plate = box((24, 38, PLATE), (0, 0, PLATE / 2)) - tube(8.35, 6, (0, 7.5, 2))
    for x, y in PADS:
        plate -= tube(1.17, 6, (x, y + 7.5, 2))
        if flush:
            plate -= tube(2.15, 2, (x, y + 7.5, 2.3))
    return plate


def horn_sample():
    # 91 represents the 3 mm arm. This one matches the thinner load-bearing links.
    disc = tube(9.4, PLATE, (0, 0, PLATE / 2)) - tube(3.1, 6, (0, 0, 2))
    for x, y in HORN_PADS:
        disc -= tube(1.17, 6, (x, y, 2))
    return disc


def cradle():
    """Unpowered nest, shaft up, connectors accessible from both long sides."""
    base = box((78, 54, 4), (0, 0, 2)) - tube(9.2, 8, (0, 7.5, 2))
    for sign in (-1, 1):
        for y in (-20, 20):
            base -= tube(2.3, 8, (31 * sign, y, 2))
        # A removable 4.8 mm strap passes under the plate between support rails.
        base -= box((3, 7, 8), (17 * sign, -12, 2))
        base += box((26.6, 3, 6), (0, sign * 18.8, 6))
        for x in (-11.8, 11.8):
            base += box((3, 4, 6), (x, sign * 15.4, 6))
    motor = box((20, 34, 23), (0, 0, 15.5)) + tube(8, 29, (0, 7.5, 15.5))
    if (base ^ motor).volume() > 0.001:
        raise ValueError("XL330 envelope interferes with bench cradle")
    return base


def motor_blank():
    # A stationary alignment block for an unpowered mock-up. No threads or idler.
    case = box((20, 34, 23), (0, 0, 11.5)) + tube(8, 3, (0, 7.5, 24.5))
    for x, y in PADS:
        case -= tube(1.17, 26, (x, y + 7.5, 12))
    for x, y in HORN_PADS:
        case -= tube(1.17, 6, (x, y + 7.5, 25))
    # Flat base, open centre to save material and mark the dummy.
    return case - tube(3.1, 30, (0, 7.5, 13)) - box((12, 10, 30), (0, -8, 13))


def force_sample():
    # Flat bed for an 18.33 mm round sensor. Leave a straight exit for the tail.
    tray = box((32, 38, 3), (0, -4, 1.5))
    recess = tube(9.6, 2, (0, 0, 3.2)) + box((12, 25, 2), (0, -12, 3.2))
    return tray - recess


def force_button():
    # Print the broad cap down. Turn it over and centre the 8 mm boss on the FSR.
    return tube(9, 2.4, (0, 0, 1.2)) + tube(4, 2, (0, 0, 3.4))


def tools():
    yield "92_CasePlain", case_sample(False)
    yield "93_CaseRecess", case_sample(True)
    yield "94_LinkGauge", horn_sample()
    yield "95_AxisCradle", cradle()
    yield "96_ForceBed", force_sample()
    yield "97_ForceButton", force_button()
    yield "98_XL330Blank", motor_blank()
