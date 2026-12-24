# Where the traces come from

These are recordings of public phone networks. This project rescales them and
uses their ups and downs to drive an emulated link. They aren't recordings of a
rover's radio, and no result here should be read as one.

`manifest.yaml` pins every file by SHA-256.

## Raca et al., "Beyond Throughput" (committed sample)

Darijo Raca, Jason J. Quinlan, Ahmed H. Zahran and Cormac J. Sreenan,
"Beyond Throughput: a 4G LTE Dataset with Channel and Context Metrics",
ACM Multimedia Systems Conference (MMSys), 2018.
<https://doi.org/10.5281/zenodo.1219679>

Licence: [Creative Commons Attribution 4.0](https://creativecommons.org/licenses/by/4.0/),
as stated on the Zenodo record (checked 24 December 2026).

Six of the 135 traces are committed in `harness/tests/fixtures/traces/raca4g/`.
Only the file names were changed; the contents are the original bytes.

All six were recorded on LTE except the train trace: no train recording in the
dataset stays on LTE, and this one has the largest share of it (85 %).

## Mahimahi cellular traces (downloaded, never committed)

Distributed with [Mahimahi](https://github.com/ravinet/mahimahi/tree/master/traces).
Its README says they were recorded with the Saturator tool from Keith Winstein,
Anirudh Sivaraman and Hari Balakrishnan, "Stochastic Forecasts Achieve High
Throughput and Low Delay over Cellular Networks", USENIX NSDI 2013. One of the
traces is dated 2016, and the README doesn't say more about it.

Licence: **not confirmed**. The Mahimahi repository as a whole is GPL-3.0 or
later, and its Debian copyright file covers all files, but neither the traces
folder nor its README says under which terms the recordings may be passed on.
So the files are downloaded from the original repository when they're needed,
and none of them is in this one.

## Synthetic traces

Made by `harness/rover_link_harness/traces/synthetic.py` from a fixed seed.
Apache-2.0, like the rest of this repository.
