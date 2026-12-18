# AQUA-HIVE plastic detection, hardware study

This branch starts with hardware and measurement design. It adds documentation and tabular bench data only. No detection code, firmware, purchases or physical trials. The existing [deployment draft](https://github.com/varunkumar-1234/Autonomous-lake-cleaner/pull/2) and simulation branches are not changed.

1. [Hardware specification and costs (TXT)](HARDWARE-SPECIFICATIONS.txt): camera, sonar, optics, probes, signal interfaces, spectral confirmation and assembled waterproofing.
2. [Processor and detection logic (TXT)](PROCESSOR-AND-DETECTION-LOGIC.txt): exact board/camera combinations, FPGA use cases, processing decisions for clear, mildly murky, opaque and aerated water.
3. [Bench protocol (TXT)](EVALUATION-BENCH.txt), [randomized plan (CSV)](SCREENING-PLAN.csv) and [blank run log (CSV)](BLANK-MEASUREMENT-LOG.csv).
4. [Results report (TXT)](RESULTS-REPORT.txt) and [executed analytical screen (CSV)](ANALYTICAL-SCREEN.csv): model bounds only; field performance unmeasured.
5. [Primary sources and price observations](SOURCES.txt).

Start with surface RGB and a removable polarizer. Below the surface, test short-range optics; any sonar-only return stays an unknown contact. Confirm polymer separately on the retrieved item when needed. A concentration meter is not a plastic detector.
