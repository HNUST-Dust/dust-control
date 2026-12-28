"""Validate DTA1/DTA2 and DTG1 mappings using the actual application configuration loader."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import yaml

exe, source = sys.argv[1:]
baseline = yaml.safe_load(Path(source).read_text())

def run(document, valid=True):
    with tempfile.TemporaryDirectory() as directory:
        config = Path(directory) / "dust_control.yaml"
        config.write_text(yaml.safe_dump(document))
        result = subprocess.run([exe, str(config), "--json"], text=True, capture_output=True)
        assert result.returncode == (0 if valid else 1), result.stderr
        return json.loads(result.stdout) if valid else None

def check_adapter(adapter, sig, rx_size, rx_widths, tx_size, tx_widths):
    assert adapter["layout_signature"] == sig
    for side, size, obj, widths in (
        ("rx", rx_size, 0x2050, rx_widths),
        ("tx", tx_size, 0x3051, tx_widths),
    ):
        image = adapter[side]
        assert image["bytes"] == size and len(image["mappings"]) == 1
        entries = image["mappings"][0]["entries"]
        assert [entry["bit_length"] for entry in entries] == widths
        offset = 0
        for index, entry in enumerate(entries, 1):
            assert entry["object_index"] == obj and entry["subindex"] == index
            assert entry["offset"] == offset
            offset += entry["bit_length"] // 8

layout = run(baseline)
assert not layout["hardware_accessed"] and layout["cycle_time_us"] == 125
assert layout["total_rx_bytes"] == 170 and layout["total_tx_bytes"] == 360
check_adapter(
    layout["adapters"]["adapter1"],
    0x44544131,
    90, [80, 80, 80, 240, 240],
    190, [80, 80, 80, 240, 240, 240, 240, 240, 80],
)
check_adapter(
    layout["adapters"]["adapter2"],
    0x44544132,
    80, [80] * 8,
    170, [80] * 8 + [240] * 3,
)

# Legacy DTG1 mapping remains verified.
dtg1 = copy.deepcopy(baseline)
dtg1["adapters"] = {
    "base": {
        "protocol": "dtg1",
        "alias": 0,
        "position": 0,
        "vendor_id": 3415,
        "product_code": 1146372913,
    }
}
dtg1["modules"]["chassis"] = {
    "enabled": True,
    "sensor_adapter": "base",
    "thread": {"cpu": 2, "priority": 70},
}
dtg1["modules"]["gimbal"]["adapter"] = None
dtg1["modules"]["ui"]["adapter"] = "base"
dtg1_layout = run(dtg1)
check_adapter(
    dtg1_layout["adapters"]["base"],
    0x44544731,
    60, [80] * 6,
    180, [80] * 6 + [240] * 4,
)

for period in (0, 250, 500, 1000):
    changed = copy.deepcopy(baseline)
    changed["ethercat"]["cycle_time_us"] = period
    run(changed, valid=False)

multiple = copy.deepcopy(dtg1)
for index in (1, 2):
    board = copy.deepcopy(multiple["adapters"]["base"])
    board["position"] = index
    multiple["adapters"][f"board{index}"] = board
assert run(multiple)["total_tx_bytes"] == 540
multiple["adapters"]["board2"]["position"] = 1
run(multiple, valid=False)

limited = copy.deepcopy(baseline)
limited["ethercat"]["limits"]["max_txpdo_bytes"] = 189
run(limited, valid=False)
print("DTA1/DTA2 and DTG1 mappings, fixed cycle, aggregate size and address validation passed")
