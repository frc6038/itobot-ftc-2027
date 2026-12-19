# First straight test, baseline 862aae4

Run `python3 scripts/analyze_odometry.py odometry-862aae4-20261219-144201.txt` from the repository root. The operator log stays local.

## Evidence

The session clock reset separates 293 and 132 records. All 425 were read. One initial yaw rate was unavailable. No IMU discontinuity was logged. The script excludes warnings, inhibits, faults, nonfinite required fields and gaps over 150 ms from interval estimates. It divides raw count changes and shortest signed yaw increments by monotonic elapsed time. Log fields delta and dh span individual control loops, so they cannot replace these differences.

| Quantity | Recorded peak | Clean interval peak | Diagnostic ceiling |
| --- | ---: | ---: | ---: |
| Encoder ticks/s | FL 2180, FR 2060, RL 1760 | 2164 | 2800 |
| FL minus RL, absolute ticks/s | 1180 | 1145 | 1500 |
| Absolute yaw rad/s | 3.61950 | 3.723 | 5 |

Ceilings round up a 25% margin over the larger peak. Per-loop allowances of 2 ticks, 4 differential ticks and 0.015 rad accommodate quantization and sensor timing. These are provisional plausibility checks. The straight test also stops at 60 ticks of cumulative left mismatch or 10 degrees of heading drift.

For constant full clockwise command with angular speed above 3 rad/s, sum FR minus mean FL/RL and divide by summed unwrapped yaw increments. Four disjoint five-interval windows yield 1093, 1026, 1015 and 1015 ticks/rad. Median 1020 is near the proposed 1040. Early acceleration and slip affect the estimate. No width or scale adjustment is installed.

For straight STOP events above 500 ticks/s and below 0.1 rad/s, follow uninterrupted zero commands until all three speeds are at most 40 ticks/s. Center displacement weights FL, FR, RL by 1/4, 1/2, 1/4. Initial center speed squared divided by twice the raw stopping distance gives equivalent deceleration.

| Speed (ticks/s) | Coast (ticks) | Time (ms) | Equivalent ticks/s² |
| ---: | ---: | ---: | ---: |
| 1200 | 240.75 | 598 | 2991 |
| 735 | 120.75 | 395 | 2237 |

Neither stop establishes low-power performance. No consecutive clean straight SAMPLE pair held 18–22% power. Reported 5202 motor specifications (223 RPM, 751.8 counts/output revolution) are nominal. Wheel diameter and external transmission ratio remain unconfirmed in the repository. Encoder multipliers stay at unity. The existing 0.35-inch tolerance cannot be evaluated against these data and remains unchanged behind the metric gates.

## Operator procedure

Clear the entire travel area in both directions. Front ToF is unverified and disabled in this configuration. Select **ITOBOT: Straight Tick Test**. After START release both bumpers and D-pad until Ready. Hold LB+RB and D-pad up for one forward run. Keep holding through settling. Use a new run with down for reverse after checking the first result. B, release, direction change or FTC STOP aborts. No automatic return or retry.

The provisional 400-tick target uses signed center displacement. SAFE-AUTO-003 allows 1.0 in both directions. Power rises by up to 2.2 per second, with a maximum 40 ms ramp increment per sample. Heading correction retains up to 0.05 of wheel power. The speed reference falls with remaining distance. Low-speed compensation increases effort under load. The full static breakaway request is disabled within 120 ticks. Each encoder must advance at least two ticks by 600 ms and every 400 ms thereafter while powered. The four-second deadline includes settling.

The 19 December log has a peak absolute center speed of 1675 ticks/s on clean samples with equal left and right commands, including STOP. This is a provisional feedforward reference. The highest speed with an uninterrupted straight coast to rest was 1200 ticks/s, used as the cruise reference. Braking uses the larger of two forward speed estimates (25 and 70 ms filters), an assumed 1700 ticks/s² (24% below the lower observed equivalent) and at least 50 ms lead. The speed target uses half that deceleration in the stopping-distance formula to start tapering early. No full-speed stopping distance is inferred beyond the two measured coasts. Zero command latches through settling. The diagnostic reports signed target minus actual after 250 ms stillness. The provisional screen is ±40 ticks and ±3 degrees. Review the ITOBOT_ODOMETRY StraightTick records for breakaway, heading and stopping error. Passing grants no calibration or autonomous approval.
