from PIL import Image

from quad_sim.animate_gait import create_animation


def test_default_playback_uses_the_simulated_period(tmp_path):
    path = create_animation(samples=10, output=tmp_path / "cycle.gif")
    with Image.open(path) as animation:
        durations = []
        for frame in range(animation.n_frames):
            animation.seek(frame)
            durations.append(animation.info["duration"])
    assert sum(durations) == 1000
