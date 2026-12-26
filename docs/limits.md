# Known limits and ideas

Things that are fine for now. The limits of each protection are in
[safety.md](safety.md).

**Limits**

- **Only tested on one Mac.** GitHub also runs the tests without the simulator on
  Linux. The simulator and the flights are not tested on Linux, and nothing is
  tested on Windows.
- **The badge does not cover the flights.** GitHub has no simulator, so 61 of the
  344 tests are skipped there. They run on the developer's computer.
- **Only steady wind was tested,** without gusts.
- **No early landing without our program:** if the link is lost in too much wind,
  nobody tells the drone to land.
- **Small GPS jumps:** a jump of 3 m was not noticed.

**Ideas**

- Split `src/skysearch/demo.py`. It has almost 1,200 lines.
- Make the tests faster. All of them one after another take about 25 minutes.
- Test the simulator and the flights on Linux, and the program on Windows.
