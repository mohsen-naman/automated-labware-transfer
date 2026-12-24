# Contributing

Thanks for your interest. This is a simulation project; contributions that fix bugs, improve the checks or
clarify the docs are welcome.

1. **Open an issue first** to describe the bug or the change, so we can agree on the approach before you write code.
2. **Set up (Python 3.12):** `python -m venv .venv && .venv/bin/pip install -r requirements.txt`
   (pinned versions).
3. **Check before a pull request:** rerun the tests your change touches, using the commands in the matching
   run's `command.txt` (see `docs/reproduce.md`), and explain any changed numbers.
4. **Conventions:**
   - SI units (m, rad, s) everywhere.
   - Simulator ground truth goes only to scoring code, never to the controller or the supervisor.
   - Recorded runs in `benchmark/runs/` are never edited or overwritten; a new run gets a new folder.
   - The robot models in `sim/assets/` (MuJoCo Menagerie) stay unchanged.
   - Paths come from `Path(__file__)`, never from a hard-coded home folder.
5. **Simulation only:** do not claim results on a real robot. The system has been validated in MuJoCo
   simulation, not on hardware.

By contributing you agree that your contribution is licensed under the MIT license (see `LICENSE`) and that you
follow the [Code of Conduct](CODE_OF_CONDUCT.md).
