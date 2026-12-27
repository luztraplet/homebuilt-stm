from stm import protocol as P


def test_parse_telemetry():
    t = P.parse_line("T 1234567 98.50 -1.50 0.00230 0.00210 -3.12000 TUNNELING 1")
    assert isinstance(t, P.Telemetry)
    assert t.t_us == 1234567 and t.state == "TUNNELING" and t.flags == 1
    assert abs(t.z + 3.12) < 1e-9 and abs(t.i_pA - 98.5) < 1e-9


def test_round_trip_formatters():
    t = P.parse_line(P.fmt_T(5, 12.345, -3.0, 0.1, -0.2, 4.5, "IDLE", 0))
    assert t.state == "IDLE" and abs(t.i_pA - 12.35) < 0.01 or abs(t.i_pA - 12.34) < 0.01
    px = P.parse_line(P.fmt_P(3, 17, 1.25, -42.0))
    assert (px.line, px.px) == (3, 17) and abs(px.z - 1.25) < 1e-9
    e = P.parse_line(P.fmt_E(99, "detected", z="4.5", i="120.0", sat=0))
    assert e.name == "detected" and e.data == {"z": "4.5", "i": "120.0", "sat": "0"}


def test_parse_other_lines():
    assert isinstance(P.parse_line("# ok step"), P.Reply) and P.parse_line("# ok step").ok
    r = P.parse_line("! bias settling")
    assert isinstance(r, P.Reply) and not r.ok and r.text == "bias settling"
    assert isinstance(P.parse_line("# FAULT tip protection"), P.Fault)
    assert isinstance(P.parse_line("# some info"), P.Info)
    s = P.parse_line("S 100 state=IDLE fb=0 home=7")
    assert isinstance(s, P.Status) and s.data["home"] == "7"


def test_malformed_lines_are_ignored():
    for bad in ("", "T 1 2 3", "T a b c d e f g h", "P 1 2", "E 5", "S"):
        assert P.parse_line(bad) is None, bad


def test_zmax_and_summer_limit():
    assert P.zmax(0, 0) == 10.0
    assert abs(P.zmax(5.0, 0) - 8.0) < 1e-9
    assert abs(P.zmax(2.0, 9.0) - 4.0) < 1e-9
    assert P.zmax(13.5, 0) == 0.0
    assert P.check_move(0, 0, 10) == []
    assert P.check_move(3, 3, 10) == []                    # 13.0 is on the limit
    bad = P.check_move(10, 0, 10)                          # the case from the discussion: 20 V ideal
    assert bad and "summer" in bad[0]
    assert P.check_move(0, 0, 10.5)                        # DAC range
    assert P.check_move(bias=2.6) and not P.check_move(bias=2.5)


def test_params():
    d = P.param_defaults()
    assert d["step_mode"] == 512 and d["current_mA"] == 300 and d["move_ms"] == 40
    assert d["z_eps"] == 0.0081
    assert d["trip_factor"] == 10 and d["decay_speed_Vps"] == 0.05 and d["decay_span_V"] == 0.02
    assert d["dir_invert"] == 1 and d["step_chunk"] == 1 and "trip_pA" not in d
    ok, _ = P.check_param("setpoint_pA", 100.0)
    assert ok
    ok, msg = P.check_param("current_mA", 5000)
    assert not ok and "current_mA" in msg
    ok, msg = P.check_param("nonsense", 1)
    assert not ok
    for name, (default, lo, hi, _, _) in P.PARAMS.items():
        assert lo <= default <= hi, name


def test_trip_factor_is_off_or_at_least_one_and_a_half():
    assert P.check_param("trip_factor", 0.0)[0] and P.check_param("trip_factor", 1.5)[0] and P.check_param("trip_factor", 10.0)[0]
    ok, msg = P.check_param("trip_factor", 0.9)
    assert not ok and "1.5" in msg


def test_step_mode_accepts_the_four_unit_sizes_only():
    for v in (32, 64, 128, 256, 512, 1024):
        assert P.check_param("step_mode", float(v))[0], v
    for v in (16, 48, 300, 600, 2048):
        assert not P.check_param("step_mode", float(v))[0], v
