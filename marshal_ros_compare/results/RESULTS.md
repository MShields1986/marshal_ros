# Results: CDR (same method as rmw_zenoh) and Marshal, 11 ROS 2 message types

We recorded these results on 2026-12-13. The computer was an i7-12800H with Ubuntu 22.04, ROS 2 Humble
(Fast-CDR 1.0.29), zenoh-c 1.10.2 and Marshal at commit `a2c1e83` (P1 to P14).

- **Codec times:** each value is the median of 0.4 s or more of repetitions on one P-core. The tables show the
  mean of 2 runs (`codec_rep{1,2}.*`).
- **End-to-end:** the publisher and the subscriber used different P-cores. There were 2 repetitions
  (`e2e_runs.txt`).
- **Publish rate:** all codecs used the same rate for each type and size. The cost of the slowest codec was not
  more than one third of the period.

**Marshal paths in the comparison:**

- **copy:** transform into the rosidl C struct. This path is compatible with the current ROS 2 API.
- **in-place (API):** read with the Marshal access functions, which find fields by name.
- **direct:** read in place, at offsets calculated one time for each type. Generated access functions can use
  this method.

Each path reads each field. We compared the checksum of each path with the checksum of the initial message.

## Findings

1. **Correctness.** All 35 combinations of type and size were correct on all paths. In all 280 end-to-end runs,
   the subscriber received each message with a correct checksum. These Marshal corrections were necessary:
   - **P11:** the transform converted only the first element of struct arrays.
   - **P12:** in-line arrays larger than 256 bytes lost data with no error (`Odometry` and `Imu` covariances).
   - **P13 and P14:** each allocation lookup scanned the full message, thus the read cost was O(N²). For a
     1000-marker `MarkerArray`, the in-place read time decreased from 6.3 s to 4.8 ms. The copy time decreased
     from 0.67 s to 1.9 ms.
2. **Message size.**
   - **Messages with large arrays** (Image, PointCloud2, LaserScan, OccupancyGrid) are 0.4 to 0.8 KB larger than
     CDR. The schema header is 316 to 516 B of this. Strings are 90 B larger.
   - **Small fixed messages** are 2.5 to 7.5 times the CDR size. PoseStamped is 567 B, and the CDR size is 76 B.
   - **Sequences of structs or strings** (TFMessage, MarkerArray, JointState) are 1.6 to 2.4 times the CDR size
     if they have 100 elements or more. Smaller sequences have a larger ratio, with a maximum of 8.3 times for
     one transform. Each string and each nested struct has its own allocation, with a header of 12 bytes or more.
   - With SHM, a larger message does not cause more copies. But the size is important for networks, for
     recorded data and for the CPU cache.
3. **Publish (encode into the SHM block).**
   - **Large arrays:** the time is equal to CDR (0.95 to 1.05 times).
   - **Messages with many structs:** the time is 2.5 to 6 times the CDR time. A MarkerArray with 1000 markers
     takes 1.2 ms, and CDR takes 0.47 ms. A JointState with 1000 joints takes 42 µs, and CDR takes 8 µs. The
     cause is the transform cost for each field and each allocation.
   - **Small messages:** the time increases by 0.1 to 0.5 µs. This is small compared with the Zenoh time of
     approximately 80 µs for each message.
4. **Subscribe.**
   - **Direct reads are faster than CDR for all types, but not for small fixed messages.**
     - **Large arrays:** 3 to 5 times faster (0.19 to 0.34 times the CDR time). Almost all of this time is the
       read of the data. The "field walk alone" column shows the read time for a message that is already decoded.
     - **Sequences of structs:** approximately 2 times faster (0.53 to 0.59 times the CDR time).
     - **PoseStamped, Imu and Odometry:** 0.04 to 0.1 µs slower (1.2 to 1.6 times the CDR time). The cause is the
       constant cost of the attach and verify steps.
   - **The copy path is always slower than CDR** (1.2 to 10 times). Thus a Marshal RMW that keeps the current
     message API does not make the subscriber faster. An in-place API (loaned messages or views) is necessary.
   - **The Marshal access API** is satisfactory for messages with few fields. For large sequences of structs, it is
     2 to 3 times slower than CDR. Generated access functions are necessary.
5. **End-to-end through Zenoh SHM.**
   - **Messages up to approximately 100 KB:** Zenoh causes most of the latency (p50 is approximately 160 to
     200 µs). The differences between the codecs are not significant.
   - **Messages with large arrays:** the direct and in-place paths decrease the latency and the subscriber CPU time.
     The first value is Marshal and the second value is CDR:
     - Image 1080p: p50 777 µs and 1067 µs.
     - Image 4K: p50 2.36 ms and 3.44 ms, p99 3.5 ms and 9.2 ms.
     - PointCloud2 with 1M points: p50 1.71 ms and 2.50 ms, p99 2.4 ms and 6.5 ms.
     - OccupancyGrid with 4M cells: p50 0.59 ms and 0.79 ms.
     - The subscriber CPU time for each message is 30 to 35% less.
   - **Messages with many structs:** with the direct reader, the latency is approximately equal to CDR.
     - MarkerArray with 1000 markers: 2.04 ms and 2.06 ms.
     - TFMessage with 1000 transforms: 462 µs and 425 µs.
     - For the MarkerArray, the publisher CPU time increases from 0.59 ms to 1.29 ms for each message. The
       subscriber CPU time decreases from 1.59 ms to 0.84 ms.
   - **The copy path gives the worst results.** For a large MarkerArray at 71 Hz, the copy and API paths also have a
     high p99 latency (50 to 200 ms).

**Conclusion:** Marshal is better than CDR for large sensor payloads that the subscriber reads in place. The
latency and the subscriber CPU time are lower, and the latency changes less. To get this result, generated
in-place access functions are necessary. Marshal has a higher encode cost for messages with many structs, and a
larger message size for small messages. A conversion to the current rosidl C structs removes the advantage.

### Wire size

| type | size | CDR | Marshal | Marshal − CDR | of which schema header |
|---|---|---:|---:|---:|---:|
| String | 16 chars | 25 B | 115 B | +90 B (4.60×) | 54 B |
| String | 256 chars | 265 B | 355 B | +90 B (1.34×) | 54 B |
| String | 4096 chars | 4.1 KB | 4.2 KB | +90 B (1.02×) | 54 B |
| String | 65536 chars | 65.5 KB | 65.6 KB | +90 B (1.00×) | 54 B |
| String | 1048576 chars | 1.0 MB | 1.0 MB | +90 B (1.00×) | 54 B |
| PoseStamped | fixed | 76 B | 567 B | +491 B (7.46×) | 375 B |
| Imu | fixed | 324 B | 898 B | +574 B (2.77×) | 461 B |
| Odometry | fixed | 724 B | 1.8 KB | +1.1 KB (2.48×) | 753 B |
| JointState | 6 joints | 292 B | 1.1 KB | +771 B (3.64×) | 433 B |
| JointState | 30 joints | 1.3 KB | 2.7 KB | +1.4 KB (2.05×) | 433 B |
| JointState | 100 joints | 4.4 KB | 7.6 KB | +3.2 KB (1.73×) | 433 B |
| JointState | 1000 joints | 44.0 KB | 70.7 KB | +26.7 KB (1.61×) | 433 B |
| TFMessage | 1 transforms | 100 B | 826 B | +726 B (8.26×) | 562 B |
| TFMessage | 10 transforms | 964 B | 2.9 KB | +1.9 KB (2.99×) | 562 B |
| TFMessage | 100 transforms | 9.6 KB | 23.2 KB | +13.6 KB (2.42×) | 562 B |
| TFMessage | 1000 transforms | 96.0 KB | 227.5 KB | +131.5 KB (2.37×) | 562 B |
| MarkerArray | 1 markers | 653 B | 2.7 KB | +2.0 KB (4.13×) | 1514 B |
| MarkerArray | 10 markers | 6.5 KB | 13.0 KB | +6.5 KB (2.00×) | 1514 B |
| MarkerArray | 100 markers | 64.8 KB | 115.4 KB | +50.6 KB (1.78×) | 1514 B |
| MarkerArray | 1000 markers | 648.0 KB | 1.1 MB | +492.5 KB (1.76×) | 1514 B |
| LaserScan | 360 points | 2.9 KB | 3.5 KB | +548 B (1.19×) | 393 B |
| LaserScan | 1440 points | 11.6 KB | 12.2 KB | +580 B (1.05×) | 393 B |
| LaserScan | 10000 points | 80.1 KB | 80.6 KB | +580 B (1.01×) | 393 B |
| LaserScan | 100000 points | 800.1 KB | 800.6 KB | +580 B (1.00×) | 393 B |
| OccupancyGrid | 10000 cells | 10.1 KB | 10.8 KB | +728 B (1.07×) | 516 B |
| OccupancyGrid | 250000 cells | 250.1 KB | 250.8 KB | +728 B (1.00×) | 516 B |
| OccupancyGrid | 4000000 cells | 4.0 MB | 4.0 MB | +728 B (1.00×) | 516 B |
| PointCloud2 | 1000 points | 16.1 KB | 16.8 KB | +691 B (1.04×) | 454 B |
| PointCloud2 | 10000 points | 160.1 KB | 160.8 KB | +691 B (1.00×) | 454 B |
| PointCloud2 | 100000 points | 1.6 MB | 1.6 MB | +691 B (1.00×) | 454 B |
| PointCloud2 | 1000000 points | 16.0 MB | 16.0 MB | +691 B (1.00×) | 454 B |
| Image | 160x120 | 57.7 KB | 58.1 KB | +452 B (1.01×) | 316 B |
| Image | 640x480 | 921.7 KB | 922.1 KB | +452 B (1.00×) | 316 B |
| Image | 1920x1080 | 6.2 MB | 6.2 MB | +452 B (1.00×) | 316 B |
| Image | 3840x2160 | 24.9 MB | 24.9 MB | +452 B (1.00×) | 316 B |

### Publish: encode into a preallocated buffer (µs, median)

| type | size | CDR | Marshal in-buffer | Marshal / CDR |
|---|---|---:|---:|---:|
| String | 16 chars | 0.04 | 0.13 | 3.50× |
| String | 256 chars | 0.04 | 0.13 | 3.32× |
| String | 4096 chars | 0.09 | 0.19 | 2.23× |
| String | 65536 chars | 1.46 | 2.55 | 1.75× |
| String | 1048576 chars | 43.8 | 62.9 | 1.44× |
| PoseStamped | fixed | 0.07 | 0.21 | 2.97× |
| Imu | fixed | 0.09 | 0.28 | 3.00× |
| Odometry | fixed | 0.13 | 0.43 | 3.41× |
| JointState | 6 joints | 0.12 | 0.66 | 5.56× |
| JointState | 30 joints | 0.32 | 1.77 | 5.55× |
| JointState | 100 joints | 0.90 | 4.68 | 5.20× |
| JointState | 1000 joints | 8.48 | 41.0 | 4.84× |
| TFMessage | 1 transforms | 0.08 | 0.30 | 3.72× |
| TFMessage | 10 transforms | 0.60 | 2.06 | 3.43× |
| TFMessage | 100 transforms | 6.03 | 20.0 | 3.32× |
| TFMessage | 1000 transforms | 59.3 | 195 | 3.30× |
| MarkerArray | 1 markers | 0.51 | 1.29 | 2.53× |
| MarkerArray | 10 markers | 4.76 | 12.1 | 2.53× |
| MarkerArray | 100 markers | 48.1 | 118 | 2.46× |
| MarkerArray | 1000 markers | 482 | 1221 | 2.53× |
| LaserScan | 360 points | 0.09 | 0.37 | 4.12× |
| LaserScan | 1440 points | 0.15 | 0.38 | 2.55× |
| LaserScan | 10000 points | 1.33 | 1.62 | 1.22× |
| LaserScan | 100000 points | 22.0 | 21.4 | 0.97× |
| OccupancyGrid | 10000 cells | 0.17 | 0.42 | 2.57× |
| OccupancyGrid | 250000 cells | 4.21 | 4.41 | 1.05× |
| OccupancyGrid | 4000000 cells | 98.7 | 100 | 1.02× |
| PointCloud2 | 1000 points | 0.24 | 0.64 | 2.68× |
| PointCloud2 | 10000 points | 2.67 | 3.21 | 1.20× |
| PointCloud2 | 100000 points | 39.9 | 39.2 | 0.98× |
| PointCloud2 | 1000000 points | 415 | 427 | 1.03× |
| Image | 160x120 | 0.96 | 1.26 | 1.31× |
| Image | 640x480 | 28.5 | 26.8 | 0.94× |
| Image | 1920x1080 | 162 | 158 | 0.98× |
| Image | 3840x2160 | 802 | 787 | 0.98× |

### Subscribe: decode + read every field (µs, median)

| type | size | CDR deserialize | Marshal copy-out | Marshal in-place (API) | Marshal direct | direct / CDR | field walk alone |
|---|---|---:|---:|---:|---:|---:|---:|
| String | 16 chars | 0.06 | 0.20 | 0.05 | 0.04 | 0.73× | 0.02 |
| String | 256 chars | 0.07 | 0.22 | 0.05 | 0.05 | 0.72× | 0.02 |
| String | 4096 chars | 0.19 | 0.32 | 0.13 | 0.12 | 0.60× | 0.07 |
| String | 65536 chars | 3.24 | 3.28 | 1.41 | 1.40 | 0.43× | 0.83 |
| String | 1048576 chars | 93.4 | 79.1 | 23.9 | 24.4 | 0.26× | 14.2 |
| PoseStamped | fixed | 0.11 | 1.17 | 0.41 | 0.18 | 1.58× | 0.05 |
| Imu | fixed | 0.16 | 1.41 | 0.59 | 0.20 | 1.21× | 0.06 |
| Odometry | fixed | 0.23 | 2.27 | 1.01 | 0.34 | 1.48× | 0.09 |
| JointState | 6 joints | 0.54 | 1.76 | 0.53 | 0.23 | 0.43× | 0.09 |
| JointState | 30 joints | 1.77 | 3.40 | 1.06 | 0.54 | 0.30× | 0.24 |
| JointState | 100 joints | 6.39 | 8.38 | 2.62 | 1.29 | 0.20× | 0.65 |
| JointState | 1000 joints | 58.2 | 68.9 | 21.9 | 11.5 | 0.20× | 6.35 |
| TFMessage | 1 transforms | 0.23 | 1.65 | 0.50 | 0.24 | 1.01× | 0.06 |
| TFMessage | 10 transforms | 2.16 | 4.44 | 4.20 | 1.27 | 0.59× | 0.44 |
| TFMessage | 100 transforms | 20.0 | 30.2 | 40.8 | 11.5 | 0.57× | 4.06 |
| TFMessage | 1000 transforms | 197 | 280 | 408 | 114 | 0.58× | 38.1 |
| MarkerArray | 1 markers | 1.50 | 5.38 | 4.84 | 1.02 | 0.68× | 0.45 |
| MarkerArray | 10 markers | 14.7 | 22.5 | 47.7 | 7.89 | 0.54× | 4.29 |
| MarkerArray | 100 markers | 143 | 187 | 477 | 76.4 | 0.53× | 43.2 |
| MarkerArray | 1000 markers | 1455 | 1893 | 4802 | 764 | 0.53× | 433 |
| LaserScan | 360 points | 0.28 | 1.38 | 0.57 | 0.21 | 0.77× | 0.10 |
| LaserScan | 1440 points | 0.43 | 1.59 | 0.64 | 0.33 | 0.75× | 0.23 |
| LaserScan | 10000 points | 2.25 | 4.36 | 1.28 | 0.97 | 0.43× | 0.86 |
| LaserScan | 100000 points | 30.7 | 40.2 | 8.55 | 8.26 | 0.27× | 10.1 |
| OccupancyGrid | 10000 cells | 0.38 | 1.99 | 0.75 | 0.36 | 0.95× | 0.19 |
| OccupancyGrid | 250000 cells | 6.99 | 12.2 | 2.95 | 2.69 | 0.39× | 3.21 |
| OccupancyGrid | 4000000 cells | 284 | 372 | 67.1 | 65.2 | 0.23× | 65.3 |
| PointCloud2 | 1000 points | 0.80 | 2.27 | 1.08 | 0.53 | 0.66× | 0.36 |
| PointCloud2 | 10000 points | 4.78 | 7.98 | 2.41 | 2.29 | 0.48× | 1.86 |
| PointCloud2 | 100000 points | 120 | 152 | 22.6 | 22.4 | 0.19× | 23.6 |
| PointCloud2 | 1000000 points | 1197 | 1948 | 293 | 296 | 0.25× | 297 |
| Image | 160x120 | 1.68 | 3.48 | 0.95 | 0.76 | 0.45× | 0.66 |
| Image | 640x480 | 40.0 | 52.8 | 9.83 | 9.72 | 0.24× | 10.7 |
| Image | 1920x1080 | 444 | 588 | 102 | 102 | 0.23× | 103 |
| Image | 3840x2160 | 2068 | 3196 | 700 | 694 | 0.34× | 697 |

Correctness: 35/35 type/size combinations reproduce the original checksum on every path. Largest rep-to-rep spread of a timing above 1 µs: 29%.

### End-to-end over Zenoh SHM: latency p50 / p99 (µs, send → callback done)

| type | n | rate Hz | CDR | M copy | M in-place | M direct |
|---|---|---:|---:|---:|---:|---:|
| String | 16 | 200 | 162 / 471 | 165 / 302 | 167 / 648 | 163 / 589 |
| String | 256 | 200 | 161 / 294 | 161 / 356 | 164 / 256 | 160 / 496 |
| String | 4096 | 200 | 171 / 601 | 173 / 440 | 171 / 546 | 171 / 299 |
| String | 65536 | 200 | 184 / 543 | 185 / 645 | 180 / 350 | 183 / 306 |
| String | 1048576 | 100 | 412 / 587 | 419 / 663 | 360 / 507 | 361 / 596 |
| PoseStamped | 1 | 200 | 166 / 369 | 175 / 309 | 172 / 369 | 170 / 563 |
| Imu | 1 | 200 | 160 / 267 | 174 / 372 | 172 / 295 | 170 / 292 |
| Odometry | 1 | 200 | 173 / 319 | 176 / 645 | 175 / 441 | 172 / 325 |
| JointState | 6 | 200 | 162 / 385 | 174 / 560 | 172 / 290 | 171 / 347 |
| JointState | 30 | 200 | 174 / 292 | 180 / 417 | 175 / 289 | 172 / 307 |
| JointState | 100 | 200 | 180 / 340 | 190 / 450 | 179 / 277 | 178 / 309 |
| JointState | 1000 | 200 | 248 / 484 | 296 / 891 | 239 / 485 | 228 / 422 |
| TFMessage | 1 | 200 | 167 / 274 | 174 / 292 | 172 / 275 | 170 / 319 |
| TFMessage | 10 | 200 | 175 / 408 | 180 / 366 | 180 / 358 | 174 / 309 |
| TFMessage | 100 | 200 | 199 / 387 | 226 / 455 | 233 / 448 | 203 / 324 |
| TFMessage | 1000 | 200 | 425 / 547 | 643 / 780 | 753 / 1017 | 462 / 744 |
| MarkerArray | 1 | 200 | 180 / 403 | 183 / 536 | 181 / 361 | 175 / 475 |
| MarkerArray | 10 | 200 | 196 / 643 | 216 / 586 | 242 / 410 | 193 / 519 |
| MarkerArray | 100 | 200 | 365 / 504 | 480 / 600 | 756 / 1109 | 361 / 831 |
| MarkerArray | 1000 | 71 | 2064 / 2259 | 3198 / 50.9 ms | 5889 / 209.3 ms | 2035 / 3323 |
| LaserScan | 360 | 200 | 172 / 280 | 175 / 344 | 172 / 342 | 170 / 316 |
| LaserScan | 1440 | 200 | 174 / 529 | 177 / 424 | 175 / 304 | 174 / 555 |
| LaserScan | 10000 | 200 | 187 / 297 | 189 / 305 | 184 / 381 | 183 / 802 |
| LaserScan | 100000 | 100 | 308 / 454 | 472 / 767 | 294 / 394 | 295 / 550 |
| OccupancyGrid | 10000 | 200 | 175 / 561 | 177 / 416 | 175 / 378 | 175 / 382 |
| OccupancyGrid | 250000 | 100 | 213 / 362 | 220 / 452 | 211 / 403 | 207 / 562 |
| OccupancyGrid | 4000000 | 30 | 789 / 1189 | 957 / 1420 | 591 / 893 | 585 / 1200 |
| PointCloud2 | 1000 | 200 | 175 / 701 | 179 / 471 | 177 / 433 | 173 / 430 |
| PointCloud2 | 10000 | 100 | 199 / 440 | 204 / 551 | 198 / 391 | 196 / 534 |
| PointCloud2 | 100000 | 100 | 423 / 832 | 463 / 976 | 338 / 498 | 342 / 767 |
| PointCloud2 | 1000000 | 10 | 2504 / 6474 | 3296 / 6418 | 1714 / 2921 | 1708 / 2373 |
| Image | 19200 | 200 | 180 / 352 | 184 / 625 | 179 / 517 | 179 / 464 |
| Image | 307200 | 100 | 329 / 745 | 342 / 730 | 306 / 597 | 308 / 694 |
| Image | 2073600 | 30 | 1067 / 1661 | 1362 / 1926 | 766 / 1706 | 777 / 1400 |
| Image | 8294400 | 10 | 3442 / 9220 | 4700 / 9090 | 2355 / 3422 | 2359 / 3528 |

### End-to-end: CPU per message, publisher / subscriber process (µs, includes Zenoh)

| type | n | CDR | M copy | M in-place | M direct |
|---|---|---:|---:|---:|---:|
| String | 16 | 78.3 / 87.8 | 80.1 / 91.2 | 81.4 / 87.4 | 79.2 / 87.7 |
| String | 256 | 81.0 / 87.0 | 85.1 / 87.7 | 80.8 / 86.4 | 82.1 / 84.1 |
| String | 4096 | 82.2 / 97.4 | 85.1 / 97.7 | 85.9 / 91.5 | 85.0 / 96.8 |
| String | 65536 | 96.1 / 100 | 93.3 / 98.7 | 89.8 / 93.2 | 96.4 / 89.4 |
| String | 1048576 | 228 / 251 | 257 / 233 | 253 / 171 | 253 / 171 |
| PoseStamped | 1 | 80.6 / 88.9 | 86.9 / 94.9 | 85.3 / 96.5 | 83.7 / 93.2 |
| Imu | 1 | 83.6 / 86.6 | 83.2 / 99.2 | 82.0 / 95.9 | 83.2 / 91.4 |
| Odometry | 1 | 84.9 / 97.4 | 84.8 / 98.4 | 84.4 / 99.0 | 84.9 / 92.6 |
| JointState | 6 | 82.0 / 89.7 | 82.9 / 97.1 | 85.0 / 92.4 | 84.2 / 92.7 |
| JointState | 30 | 83.0 / 98.2 | 87.0 / 97.9 | 87.2 / 97.1 | 85.0 / 93.5 |
| JointState | 100 | 81.3 / 96.3 | 89.5 / 109 | 88.4 / 96.7 | 89.5 / 96.5 |
| JointState | 1000 | 96.7 / 158 | 131 / 173 | 131 / 112 | 132 / 106 |
| TFMessage | 1 | 84.3 / 94.2 | 83.2 / 96.9 | 79.8 / 96.6 | 77.9 / 92.6 |
| TFMessage | 10 | 84.3 / 98.7 | 84.3 / 98.9 | 87.3 / 101 | 87.2 / 96.8 |
| TFMessage | 100 | 87.1 / 118 | 102 / 130 | 107 / 138 | 106 / 101 |
| TFMessage | 1000 | 146 / 290 | 280 / 375 | 284 / 475 | 281 / 188 |
| MarkerArray | 1 | 89.8 / 105 | 86.2 / 105 | 81.3 / 103 | 83.3 / 92.0 |
| MarkerArray | 10 | 91.1 / 115 | 103 / 124 | 102 / 149 | 99.9 / 103 |
| MarkerArray | 100 | 133 / 237 | 201 / 287 | 207 / 558 | 208 / 160 |
| MarkerArray | 1000 | 585 / 1593 | 1289 / 1965 | 1285 / 4616 | 1289 / 837 |
| LaserScan | 360 | 82.8 / 97.7 | 84.5 / 95.9 | 83.1 / 96.3 | 81.3 / 94.7 |
| LaserScan | 1440 | 86.9 / 98.3 | 85.4 / 94.3 | 88.1 / 98.9 | 85.6 / 88.4 |
| LaserScan | 10000 | 96.6 / 97.3 | 96.0 / 105 | 94.3 / 96.5 | 96.8 / 96.1 |
| LaserScan | 100000 | 190 / 186 | 193 / 345 | 192 / 169 | 196 / 167 |
| OccupancyGrid | 10000 | 88.2 / 99.6 | 86.7 / 99.0 | 86.2 / 97.0 | 88.8 / 91.6 |
| OccupancyGrid | 250000 | 132 / 158 | 131 / 162 | 128 / 149 | 125 / 147 |
| OccupancyGrid | 4000000 | 394 / 738 | 386 / 904 | 386 / 537 | 391 / 530 |
| PointCloud2 | 1000 | 87.4 / 98.1 | 88.0 / 97.2 | 84.3 / 95.7 | 87.4 / 92.8 |
| PointCloud2 | 10000 | 119 / 153 | 122 / 153 | 119 / 145 | 120 / 144 |
| PointCloud2 | 100000 | 182 / 303 | 187 / 346 | 179 / 220 | 189 / 217 |
| PointCloud2 | 1000000 | 1103 / 2514 | 1124 / 3244 | 1113 / 1686 | 1087 / 1675 |
| Image | 19200 | 90.3 / 97.5 | 89.6 / 99.6 | 87.0 / 96.4 | 91.2 / 93.4 |
| Image | 307200 | 207 / 190 | 202 / 207 | 200 / 171 | 205 / 165 |
| Image | 2073600 | 473 / 950 | 483 / 1218 | 479 / 639 | 487 / 643 |
| Image | 8294400 | 1356 / 3190 | 1378 / 4396 | 1349 / 2054 | 1359 / 2068 |

Delivery: every message received with a correct checksum in every run.
