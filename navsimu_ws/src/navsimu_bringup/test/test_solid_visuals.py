from pathlib import Path
import sys

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
from solid_visuals import add_solid_shelf_visuals, cap_real_time_factor, write_feature_texture, write_feature_textures  # noqa: E402


def test_adds_visual_only_boxes_matching_collision_geometry():
    sdf = """<sdf version="1.7"><world name="warehouse">
    <include><uri>https://fuel.gazebosim.org/1.0/MovAi/models/shelf_big</uri>
      <name>shelf_big_3</name><pose>3.5 9.5 0 0 0 1.57</pose></include>
    <include><uri>https://fuel.gazebosim.org/1.0/MovAi/models/shelf</uri>
      <name>shelf_7</name><pose>0.4 -2 0 0 0 0</pose></include>
    <include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Jersey Barrier</uri>
      <name>barrier_0</name><pose>-10.4 14.75 0 0 0 1.57</pose></include>
    <include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Chair</uri>
      <name>chair_0</name><pose>14.3 -5.5 0 0 0 3</pose></include>
    </world></sdf>"""
    out = add_solid_shelf_visuals(sdf)
    assert out.count('navsimu_solid_') == 3
    assert 'navsimu_solid_shelf_big_3' in out
    assert '<pose>3.500000 9.500000 0.000000 0.000000 0.000000 1.570000</pose>' in out
    assert '<size>2.10000 18.00000 6.00000</size>' in out
    assert '<size>3.60000 0.60000 1.80000</size>' in out
    assert '<size>4.06542 0.30630 1.14300</size>' in out
    assert 'navsimu_solid_chair_0' not in out
    # visual-only overlays must not add collision geometry
    assert '<collision' not in out[out.index('navsimu_solid_'):]
    # idempotence guard: a second pass would duplicate unless stripped; the
    # function works on the upstream world text, which never contains overlays.
    assert add_solid_shelf_visuals('<sdf><world></world></sdf>') == '<sdf><world></world></sdf>'


def test_feature_texture_png_and_pbr_map(tmp_path):
    tex = tmp_path / "texture.png"
    uri = write_feature_texture(str(tex), seed=7)
    data = tex.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    assert uri == "file://" + str(tex)
    sdf = """<sdf version="1.7"><world name="warehouse">
    <include><uri>https://fuel.gazebosim.org/1.0/MovAi/models/shelf</uri>
      <name>shelf_7</name><pose>0.4 -2 0 0 0 0</pose></include>
    <include><uri>https://fuel.gazebosim.org/1.0/MovAi/models/shelf</uri>
      <name>shelf_8</name><pose>0.4 2 0 0 0 0</pose></include>
    </world></sdf>"""
    uris = write_feature_textures(str(tmp_path / "tex"), 2)
    assert len(uris) == 2
    assert (tmp_path / "tex" / "navsimu_shelf_texture_00.png").read_bytes() != (
        tmp_path / "tex" / "navsimu_shelf_texture_01.png"
    ).read_bytes()
    out = add_solid_shelf_visuals(sdf, texture_uris=uris)
    assert f"<albedo_map>{uris[0]}</albedo_map>" in out
    assert f"<albedo_map>{uris[1]}</albedo_map>" in out
    assert "<diffuse_map>" not in out
    assert "<collision" not in out[out.index("navsimu_solid_"):]


def test_cap_real_time_factor_sets_physics_rtf_and_validates():
    import pytest
    sdf = "<sdf><world><physics type='ode'><max_step_size>0.003</max_step_size><real_time_factor>1.0</real_time_factor></physics></world></sdf>"
    out = cap_real_time_factor(sdf, 0.15)
    assert "<real_time_factor>0.15</real_time_factor>" in out
    assert out.count("<real_time_factor>") == 1
    assert "<max_step_size>0.003</max_step_size>" in out
    # inserts a tag when the world only has a physics element
    out2 = cap_real_time_factor("<sdf><world><physics type='ode'/></world></sdf>", 0.2)
    assert (
        "<physics type='ode'>\n      <real_time_factor>0.2</real_time_factor>\n    </physics>"
        in out2
    )
    out3 = cap_real_time_factor("<sdf><world><physics type='ode'></physics></world></sdf>", 0.2)
    assert "<physics type='ode'>\n      <real_time_factor>0.2</real_time_factor>" in out3
    with pytest.raises(ValueError):
        cap_real_time_factor(sdf, 0.0)
    with pytest.raises(ValueError):
        cap_real_time_factor(sdf, 1.5)
    with pytest.raises(ValueError):
        cap_real_time_factor("<sdf></sdf>", 0.5)
