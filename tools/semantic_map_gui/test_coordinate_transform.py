from __future__ import annotations

from semantic_map_model import MapInfo


def assert_close(value: float, expected: float, eps: float = 1e-9) -> None:
    if abs(value - expected) > eps:
        raise AssertionError(f"Expected {expected}, got {value}")


def main() -> None:
    map_info = MapInfo(
        frame_id="map",
        resolution=0.02,
        width=200,
        height=200,
        origin=[0.0, 0.0, 0.0],
        image="/tmp/arena.pgm",
    )

    samples = [(0.0, 0.0), (10.0, 20.0), (50.5, 60.5), (199.0, 199.0)]
    for u, v in samples:
        x, y = map_info.pixel_to_map(u, v)
        uu, vv = map_info.map_to_pixel(x, y)
        assert_close(uu, u)
        assert_close(vv, v)

    x, y = map_info.pixel_to_map(0.0, 0.0)
    assert_close(x, 0.01)
    assert_close(y, 3.99)
    print("coordinate transform tests passed")


if __name__ == "__main__":
    main()
