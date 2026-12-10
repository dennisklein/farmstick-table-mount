"""Material and hardware data for the FE and the hand calculations. Units N, mm, MPa.
One place, so that every script uses the same numbers. Ranges are (low, high)."""

# ---- printed PLA NX2 (Extrudr data sheet: E 2600, tensile 47, Vicat 60 degC) ----
E_WALL = 2200.0             # solid print (perimeters, top and bottom layers), a little below the data sheet
E_INFILL = (250.0, 400.0)   # 40 % gyroid: an estimate, no test data
WALL_T = 2.2                # 5 perimeters
SKIN_T = 1.0                # 5 top and 5 bottom layers of 0.2 mm
PLA_ALLOW = 40.0            # short-term allowable stress; keep constant loads under 10 (creep)
NU = 0.35


def core_modulus(t, e_infill=E_INFILL[1]):
    """2D models: modulus of the infilled core, smeared through the part thickness t
    (two solid skins + infill). 12 mm with 400 MPa infill gives 700 MPa."""
    return (2*SKIN_T*E_WALL + (t - 2*SKIN_T)*e_infill)/t


# ---- steel ----
# The axles and the plunger pins are cut from A2 stainless threaded rod (bought, no property
# class on the listing). ISO 3506-1: A2-50 has Rp0.2 = 210, A2-70 has 450. 8.8 is shown for
# comparison (the first design asked for it).
STEEL_YIELD = {'A2-50': 210.0, 'A2-70': 450.0, '8.8': 640.0}
ROD = ('A2-50', 'A2-70')    # the range a rod without a class mark can have
E_STEEL = 193e3             # austenitic stainless
D3_M6, D3_M8 = 4.77, 6.47   # thread minor diameters
D_M6 = 6.0
M3_AS = 5.03                # M3 stress area, mm2
SHEAR = 0.58                # shear yield / tensile yield

# ---- TPU: Extrudr FLEX medium, Shore 98A (bought) ----
# The data sheet gives no modulus (tensile 40 MPa, 17 MPa at 100 % strain). Gent's relation
# gives about 110 MPa for Shore 98A; a printed part is softer.
E_TPU = (60.0, 150.0)
MU_PAD = (0.4, 0.8)         # TPU pad on a wood or laminate tabletop: an assumption

# ---- bought parts ----
C0_608 = 1370.0             # 608ZZ static load rating
# M6x15 screw-in insert in the tabletop: mean pull-out load. Rampa data sheet for chipboard:
# 109 to 233 kg for M6x15 / M6x18. Use one third as the work limit. A hollow-core top: no data.
INSERT_PULLOUT = (1070.0, 2290.0)
INSERT_WORK = 1/3
