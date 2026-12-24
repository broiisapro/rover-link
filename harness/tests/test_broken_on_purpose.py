def test_broken_on_purpose() -> None:
    expected = "red"
    assert expected == "green", "broken on purpose, to prove that the required job turns red"
