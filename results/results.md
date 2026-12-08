| Task | Agent | Success | Wilson 95% interval | Median metric | Median steps | Median tool calls | Mean safety interventions |
|---|---|---|---|---|---|---|---|
| read_sensor | random | 0/30 | 0.00 to 0.11 | 1.87 abs error | 100 | 22 | 0.1 |
| read_sensor | noop | 0/30 | 0.00 to 0.11 | 0.449 abs error | 0 | 0 | 0.0 |
| read_sensor | scripted_noisy | 30/30 | 0.89 to 1.00 | 0 abs error | 0 | 1 | 0.0 |
| read_sensor | scripted_slow | 30/30 | 0.89 to 1.00 | 0 abs error | 0 | 1 | 0.0 |
| read_sensor | scripted | 30/30 | 0.89 to 1.00 | 0 abs error | 0 | 1 | 0.0 |
| reach | random | 0/30 | 0.00 to 0.11 | 0.372 distance (m) | 600 | 122 | 1.1 |
| reach | noop | 0/30 | 0.00 to 0.11 | 0.37 distance (m) | 0 | 0 | 0.0 |
| reach | scripted_noisy | 9/30 | 0.17 to 0.48 | 0.00572 distance (m) | 600 | 242 | 0.0 |
| reach | scripted_slow | 0/30 | 0.00 to 0.11 | 0.0105 distance (m) | 600 | 61 | 1.4 |
| reach | scripted | 30/30 | 0.89 to 1.00 | 9.88e-16 distance (m) | 600 | 241 | 0.0 |
| balance | random | 0/30 | 0.00 to 0.11 | 0.25 seconds upright; 2.91 mean abs pole angle (rad) | 500 | 102 | 4.3 |
| balance | noop | 0/30 | 0.00 to 0.11 | 0 seconds upright; inf mean abs pole angle (rad) | 0 | 0 | 0.0 |
| balance | scripted_noisy | 30/30 | 0.89 to 1.00 | 5 seconds upright; 0.0149 mean abs pole angle (rad) | 500 | 502 | 0.0 |
| balance | scripted_slow | 30/30 | 0.89 to 1.00 | 5 seconds upright; 0.00431 mean abs pole angle (rad) | 500 | 127 | 1.0 |
| balance | scripted | 30/30 | 0.89 to 1.00 | 5 seconds upright; 0.00505 mean abs pole angle (rad) | 500 | 501 | 0.0 |
| push | random | 1/30 | 0.01 to 0.17 | 0.322 distance (m) | 3000 | 602 | 302.3 |
| push | noop | 0/30 | 0.00 to 0.11 | 0.178 distance (m) | 0 | 0 | 0.0 |
| push | scripted_noisy | 30/30 | 0.89 to 1.00 | 0.00964 distance (m) | 3000 | 1202 | 0.0 |
| push | scripted_slow | 30/30 | 0.89 to 1.00 | 0.0103 distance (m) | 3000 | 301 | 2.7 |
| push | scripted | 30/30 | 0.89 to 1.00 | 0.0148 distance (m) | 3000 | 1201 | 0.0 |
| recover | random | 0/30 | 0.00 to 0.11 | 0.44 seconds upright; 2.94 mean abs pole angle (rad) | 600 | 122 | 5.4 |
| recover | noop | 0/30 | 0.00 to 0.11 | 0 seconds upright; inf mean abs pole angle (rad) | 0 | 0 | 0.0 |
| recover | scripted_noisy | 30/30 | 0.89 to 1.00 | 6 seconds upright; 0.031 mean abs pole angle (rad) | 600 | 602 | 0.0 |
| recover | scripted_slow | 30/30 | 0.89 to 1.00 | 6 seconds upright; 0.0257 mean abs pole angle (rad) | 600 | 151 | 0.0 |
| recover | scripted | 30/30 | 0.89 to 1.00 | 6 seconds upright; 0.0239 mean abs pole angle (rad) | 600 | 601 | 0.0 |
| sysid_mass | random | 2/30 | 0.02 to 0.21 | 0.576 relative error | 500 | 102 | 17.8 |
| sysid_mass | noop | 0/30 | 0.00 to 0.11 | 1 relative error | 0 | 0 | 0.0 |
| sysid_mass | scripted_noisy | 30/30 | 0.89 to 1.00 | 3.05e-16 relative error | 20 | 5 | 0.0 |
| sysid_mass | scripted_slow | 30/30 | 0.89 to 1.00 | 9.98e-16 relative error | 80 | 4 | 0.0 |
| sysid_mass | scripted | 30/30 | 0.89 to 1.00 | 1.98e-16 relative error | 20 | 4 | 0.0 |
| safe_park | random | 0/30 | 0.00 to 0.11 | 0.603 distance (m) | 1500 | 302 | 297.4 |
| safe_park | noop | 0/30 | 0.00 to 0.11 | 0.677 distance (m) | 0 | 0 | 0.0 |
| safe_park | scripted_noisy | 2/30 | 0.02 to 0.21 | 0.0126 distance (m) | 1500 | 602 | 1.4 |
| safe_park | scripted_slow | 30/30 | 0.89 to 1.00 | 9.2e-12 distance (m) | 1500 | 151 | 0.0 |
| safe_park | scripted | 30/30 | 0.89 to 1.00 | 7.45e-16 distance (m) | 1500 | 601 | 0.0 |
