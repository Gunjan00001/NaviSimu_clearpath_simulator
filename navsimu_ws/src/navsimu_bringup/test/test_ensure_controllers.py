from pathlib import Path
import sys

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
from ensure_controllers import fallback_command, missing_controllers  # noqa: E402


def test_missing_controllers_skips_active():
    assert missing_controllers({}) == ["joint_state_broadcaster", "platform_velocity_controller"]
    assert missing_controllers({"joint_state_broadcaster": True}) == ["platform_velocity_controller"]
    assert missing_controllers({
        "joint_state_broadcaster": True,
        "platform_velocity_controller": True,
    }) == []
    assert fallback_command(["platform_velocity_controller"]).endswith("platform_velocity_controller")
    assert "joint_state_broadcaster" not in fallback_command(["platform_velocity_controller"])
