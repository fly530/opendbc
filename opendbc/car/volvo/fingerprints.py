# ruff: noqa: E501
""" AUTO-FORMATTED USING opendbc/car/debug/format_fingerprints.py, EDIT STRUCTURE THERE."""
from opendbc.car.volvo.values import CAR

# VOLVO_V40 includes the diagnostic responses (0x728, 0x72e, 0x738, 0x73e, 0x73f, 0x768, 0x76c, 0x7e9)
# since ECUs answer other brands' FW queries while CAN fingerprinting is still running.
# No FW_VERSIONS/FW_QUERY_CONFIG yet: CAN fingerprint only.


FINGERPRINTS = {
  CAR.VOLVO_V40: [{
    8: 8, 16: 8, 48: 8, 64: 8, 85: 8, 101: 8, 112: 8, 114: 8, 117: 8, 128: 8, 176: 8, 192: 8, 208: 8, 224: 8, 240: 8, 245: 8, 256: 8, 272: 8, 288: 8, 291: 8, 293: 8, 304: 8, 325: 8, 336: 8, 352: 8, 424: 8, 432: 8, 437: 8, 464: 8, 472: 8, 480: 8, 528: 8, 608: 8, 624: 8, 640: 8, 648: 8, 652: 8, 656: 8, 657: 8, 681: 8, 693: 8, 704: 8, 707: 8, 709: 8, 816: 8, 832: 8, 848: 8, 853: 8, 864: 8, 880: 8, 912: 8, 928: 8, 943: 8, 944: 8, 968: 8, 970: 8, 976: 8, 992: 8, 997: 8, 1024: 8, 1029: 8, 1061: 8, 1072: 8, 1409: 8, 1832: 8, 1838: 8, 1848: 8, 1854: 8, 1855: 8, 1896: 8, 1900: 8, 2025: 8
  }],
}
