from amr_bench.gtest_report import parse_xml, render

XML = """<?xml version="1.0" encoding="UTF-8"?>
<testsuites tests="3" failures="1">
  <testsuite name="Estop" tests="3">
    <testcase name="E1" value_param="0.5" status="run" result="completed" time="0"
              classname="Speeds/EstopStop" latch_ms="1" stop_ms="236" />
    <testcase name="E2" status="run" result="completed" time="0" classname="Estop">
      <properties><property name="worst" value="60"/></properties>
      <failure message="boom"/>
    </testcase>
    <testcase name="E3" status="notrun" result="skipped" time="0" classname="Estop">
      <skipped/>
    </testcase>
  </testsuite>
</testsuites>
"""


def test_parse_properties_status_and_params():
    cases = parse_xml(XML)
    assert [c.name for c in cases] == ["E1", "E2", "E3"]
    assert cases[0].param == "0.5"
    assert cases[0].properties == {"latch_ms": "1", "stop_ms": "236"}
    assert cases[0].passed
    assert cases[1].properties == {"worst": "60"}
    assert not cases[1].passed and not cases[1].skipped
    assert cases[2].skipped


def test_render_marks_failures():
    meta = {"command": "x", "git": {"commit": "abc"}, "host": {}, "seed": None}
    text = render("T", parse_xml(XML), meta)
    assert "3 tests, 1 failed, 1 skipped." in text
    assert "| Speeds/EstopStop.E1 | 0.5 | pass | latch_ms = 1, stop_ms = 236 |" in text
    assert "**FAIL**" in text
    assert "commit `abc`" in text
