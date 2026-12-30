# Large paired bearing-estimator study

8000 timing fits; 800 separate traced fits.

Matched synthetic dynamics, not physical or image-detector validation. Fit time includes initialization and diagnostics, excludes future prediction. All failures/nonconvergence retained. Error quantiles conditional on returned predictions. Within-10-cm success uses all requests, not only status ok.

## window=0.1s,noise=0rad

### Finite differences
- Requested 1000; statuses {'not_converged': 771, 'weak_spin': 30, 'ill_conditioned': 99, 'ok': 98, 'spin_at_bound': 2}
- <=10 cm: 230/1000; Wilson95 [0.20497969372023053, 0.2570867558619693]
- Fit ms {'median': 216.2641184986569, 'p90': 275.47925531398505, 'p95': 311.0315809492021, 'p99': 418.8163208973128, 'max': 854.4914770172909}
- Returned future-error m {'median': 0.3184910139459437, 'p90': 1.9595726720365865, 'p95': 4.668512650258632, 'p99': 16.151035956758516, 'max': 22.49549526360178}
- Returned angular RMS rad {'median': 1.9477567130769459e-07, 'p90': 1.5490331356606632e-06, 'p95': 4.351211812154878e-06, 'p99': 1.8335295015384375e-05, 'max': 0.00045462832511187275}
- Returned spin-error rad/s {'median': 110.23882814939552, 'p90': 302.7683239745527, 'p95': 475.55558395127474, 'p99': 1317.7246702707869, 'max': 3102.8408246669082}

### Explicit sensitivities
- Requested 1000; statuses {'not_converged': 764, 'ill_conditioned': 108, 'ok': 100, 'weak_spin': 27, 'spin_at_bound': 1}
- <=10 cm: 232/1000; Wilson95 [0.20689343939858929, 0.2591577031496683]
- Fit ms {'median': 140.09934896603227, 'p90': 185.979446338024, 'p95': 218.26631076401097, 'p99': 277.25271951640025, 'max': 493.40502789709717}
- Returned future-error m {'median': 0.32106819797380587, 'p90': 1.914883982487215, 'p95': 4.486425426564927, 'p99': 15.046552654321847, 'max': 22.49544342409907}
- Returned angular RMS rad {'median': 1.9599748013970633e-07, 'p90': 1.5535213459847644e-06, 'p95': 4.514099921848955e-06, 'p99': 1.79143855299988e-05, 'max': 0.000454754615044771}
- Returned spin-error rad/s {'median': 111.52735246422618, 'p90': 299.70827814313867, 'p95': 466.7125707509226, 'p99': 1328.4832212389108, 'max': 3143.65109740326}

### Paired statistics

~~~json
{
  "n": 1000,
  "unpaired_rows": 0,
  "speedup_fd_time_over_sensitivity_time": {
    "median": 1.5381062927865259,
    "p90": 1.7928767880183556,
    "p95": 1.9095960820297733,
    "p99": 2.5890262088355533,
    "max": 5.512291475570521
  },
  "median_speedup_case_bootstrap95": [
    1.5236038279471802,
    1.5485326130911683
  ],
  "mean_log_runtime_ratio": 0.4242021480915904,
  "mean_log_runtime_ratio_case_bootstrap95": [
    0.41369879061305237,
    0.43441651399112646
  ],
  "joint_returned_accuracy_n": 1000,
  "joint_returned_speedup_fd_over_sensitivity": {
    "median": 1.5381062927865259,
    "p90": 1.7928767880183556,
    "p95": 1.9095960820297733,
    "p99": 2.5890262088355533,
    "max": 5.512291475570521
  },
  "future_error_difference_fd_minus_sensitivity_m": {
    "median": 4.79486267880624e-10,
    "p90": 0.03648564697317553,
    "p95": 0.06799208104864647,
    "p99": 0.2846334208779495,
    "max": 6.860084468722802
  },
  "median_error_difference_case_bootstrap95": [
    -2.337410971973205e-06,
    1.7477656167289017e-06
  ],
  "error_wins_tolerance_1um": {
    "sensitivity": 482,
    "finite_difference": 473,
    "tie": 45
  },
  "discordant_success_counts": {
    "finite_difference_only_success": 10,
    "sensitivity_only_success": 12
  },
  "success_rate_difference_sensitivity_minus_fd_case_bootstrap95": [
    -0.007,
    0.012
  ],
  "bootstrap_resamples": 2000,
  "bootstrap_unit": "paired launch case within this condition; case-sampling, not timing repeatability"
}
~~~

## window=0.1s,noise=0.001rad

### Finite differences
- Requested 1000; statuses {'not_converged': 297, 'ill_conditioned': 176, 'spin_at_bound': 260, 'weak_spin': 258, 'ok': 9}
- <=10 cm: 4/1000; Wilson95 [0.0015565881404084308, 0.010239556277262253]
- Fit ms {'median': 362.58686997462064, 'p90': 491.25563440611586, 'p95': 529.1429223143494, 'p99': 633.9206502167507, 'max': 1083.1395380664617}
- Returned future-error m {'median': 3.314384443584118, 'p90': 17.239859645296544, 'p95': 19.357484148127057, 'p99': 25.754315632330613, 'max': 28.9498851974803}
- Returned angular RMS rad {'median': 0.0009228350255656946, 'p90': 0.001263632201276873, 'p95': 0.0013702088299349594, 'p99': 0.0015809284631123624, 'max': 0.0017868840236397036}
- Returned spin-error rad/s {'median': 1546.2899869248495, 'p90': 3180.9603718817475, 'p95': 3564.244975567014, 'p99': 4221.028093122703, 'max': 4990.728019712339}

### Explicit sensitivities
- Requested 1000; statuses {'not_converged': 302, 'failed': 78, 'spin_at_bound': 260, 'weak_spin': 239, 'ill_conditioned': 112, 'ok': 9}
- <=10 cm: 3/1000; Wilson95 [0.0010207838811386186, 0.008783014053503173]
- Fit ms {'median': 226.13557247677818, 'p90': 311.1349670798518, 'p95': 338.65234932745807, 'p99': 489.4479894894175, 'max': 715.8717329148203}
- Returned future-error m {'median': 3.11472808005317, 'p90': 17.303016361048606, 'p95': 19.905788576882625, 'p99': 25.82860615258481, 'max': 28.9543076791816}
- Returned angular RMS rad {'median': 0.000919400576133413, 'p90': 0.0012649345969486362, 'p95': 0.0013702434254638813, 'p99': 0.0015812547979032149, 'max': 0.0017902152728888421}
- Returned spin-error rad/s {'median': 1716.2132254440016, 'p90': 3219.8484735058732, 'p95': 3560.3892467037413, 'p99': 4304.819996760505, 'max': 4974.614480801695}

### Paired statistics

~~~json
{
  "n": 1000,
  "unpaired_rows": 0,
  "speedup_fd_time_over_sensitivity_time": {
    "median": 1.5408853410343055,
    "p90": 2.1358575696066135,
    "p95": 2.737526941406039,
    "p99": 3.7833922701271754,
    "max": 6.260096533466292
  },
  "median_speedup_case_bootstrap95": [
    1.526630580015423,
    1.5599205520746364
  ],
  "mean_log_runtime_ratio": 0.46454696509751975,
  "mean_log_runtime_ratio_case_bootstrap95": [
    0.44804668428947547,
    0.48136964492856865
  ],
  "joint_returned_accuracy_n": 922,
  "joint_returned_speedup_fd_over_sensitivity": {
    "median": 1.5261114136151073,
    "p90": 1.9124584526273465,
    "p95": 2.1244729883066222,
    "p99": 2.90039723098503,
    "max": 4.149511849374537
  },
  "future_error_difference_fd_minus_sensitivity_m": {
    "median": -4.2381611997655e-07,
    "p90": 0.16254014168492462,
    "p95": 0.7249691853959263,
    "p99": 3.3272192187045477,
    "max": 14.551453688149193
  },
  "median_error_difference_case_bootstrap95": [
    -2.1465691790076292e-05,
    6.599030935594527e-06
  ],
  "error_wins_tolerance_1um": {
    "sensitivity": 448,
    "finite_difference": 458,
    "tie": 16
  },
  "discordant_success_counts": {
    "finite_difference_only_success": 2,
    "sensitivity_only_success": 1
  },
  "success_rate_difference_sensitivity_minus_fd_case_bootstrap95": [
    -0.005,
    0.002
  ],
  "bootstrap_resamples": 2000,
  "bootstrap_unit": "paired launch case within this condition; case-sampling, not timing repeatability"
}
~~~

## window=0.5s,noise=0rad

### Finite differences
- Requested 1000; statuses {'ok': 954, 'not_converged': 44, 'ill_conditioned': 2}
- <=10 cm: 982/1000; Wilson95 [0.9717267448294926, 0.9885842599904322]
- Fit ms {'median': 273.1478195055388, 'p90': 533.9492741739377, 'p95': 629.0959143254438, 'p99': 748.6206419079099, 'max': 1170.9140919847414}
- Returned future-error m {'median': 3.0549616458562875e-14, 'p90': 3.236872280129365e-13, 'p95': 0.004333869759479504, 'p99': 0.1529976290632205, 'max': 13.257210837239926}
- Returned angular RMS rad {'median': 3.3601792075895535e-16, 'p90': 1.1068703873042528e-15, 'p95': 2.7753383896995338e-06, 'p99': 0.00018887677485587625, 'max': 0.009308458720657812}
- Returned spin-error rad/s {'median': 2.2519038996075456e-11, 'p90': 1.438301554040137e-10, 'p95': 6.6883259799777655, 'p99': 255.83000389667365, 'max': 1064.9716960530282}

### Explicit sensitivities
- Requested 1000; statuses {'ok': 953, 'not_converged': 44, 'ill_conditioned': 3}
- <=10 cm: 981/1000; Wilson95 [0.9705155440876868, 0.9878031142492091]
- Fit ms {'median': 220.48105002613738, 'p90': 432.245261350181, 'p95': 506.29785350174643, 'p99': 615.5532679450698, 'max': 985.5688179377466}
- Returned future-error m {'median': 3.135087170655568e-14, 'p90': 3.3075776571539106e-13, 'p95': 0.005744317341536839, 'p99': 0.17492684153632662, 'max': 13.255891420521658}
- Returned angular RMS rad {'median': 3.0587516804614037e-16, 'p90': 7.548656725775933e-16, 'p95': 2.9180781621610437e-06, 'p99': 0.0001888767748555003, 'max': 0.00930852370352817}
- Returned spin-error rad/s {'median': 2.268344138962598e-11, 'p90': 1.5967844818123209e-10, 'p95': 7.918302745515048, 'p99': 245.4075702757401, 'max': 1064.8435446694136}

### Paired statistics

~~~json
{
  "n": 1000,
  "unpaired_rows": 0,
  "speedup_fd_time_over_sensitivity_time": {
    "median": 1.2555297940944485,
    "p90": 1.3972363013134155,
    "p95": 1.4442321230456212,
    "p99": 1.6339679082475462,
    "max": 3.045292892016751
  },
  "median_speedup_case_bootstrap95": [
    1.247193151583844,
    1.2630142762786876
  ],
  "mean_log_runtime_ratio": 0.22212282587620763,
  "mean_log_runtime_ratio_case_bootstrap95": [
    0.21475709264082735,
    0.2292503776224596
  ],
  "joint_returned_accuracy_n": 1000,
  "joint_returned_speedup_fd_over_sensitivity": {
    "median": 1.2555297940944485,
    "p90": 1.3972363013134155,
    "p95": 1.4442321230456212,
    "p99": 1.6339679082475462,
    "max": 3.045292892016751
  },
  "future_error_difference_fd_minus_sensitivity_m": {
    "median": 5.441793801506009e-16,
    "p90": 5.5912307661127664e-14,
    "p95": 2.0679486499539572e-13,
    "p99": 0.0007607485982024373,
    "max": 0.05555964944596814
  },
  "median_error_difference_case_bootstrap95": [
    -7.043729692659015e-16,
    1.6040726050822999e-15
  ],
  "error_wins_tolerance_1um": {
    "sensitivity": 23,
    "finite_difference": 24,
    "tie": 953
  },
  "discordant_success_counts": {
    "finite_difference_only_success": 1,
    "sensitivity_only_success": 0
  },
  "success_rate_difference_sensitivity_minus_fd_case_bootstrap95": [
    -0.0030249999999999986,
    0.0
  ],
  "bootstrap_resamples": 2000,
  "bootstrap_unit": "paired launch case within this condition; case-sampling, not timing repeatability"
}
~~~

## window=0.5s,noise=0.001rad

### Finite differences
- Requested 1000; statuses {'weak_spin': 570, 'ok': 277, 'ill_conditioned': 46, 'not_converged': 106, 'spin_at_bound': 1}
- <=10 cm: 327/1000; Wilson95 [0.2986345103891364, 0.35668954804686565]
- Fit ms {'median': 422.8870230726898, 'p90': 1060.3416215162724, 'p95': 1167.5398460007273, 'p99': 1360.1229452295229, 'max': 1757.4214880587533}
- Returned future-error m {'median': 0.1899773261987564, 'p90': 0.6643128778978986, 'p95': 0.8718885153733859, 'p99': 1.506616110845515, 'max': 13.475257206744107}
- Returned angular RMS rad {'median': 0.0011969047104596637, 'p90': 0.0014481882254883402, 'p95': 0.0015083604464969154, 'p99': 0.0016325100092285866, 'max': 0.0019136447311790615}
- Returned spin-error rad/s {'median': 138.09186251853964, 'p90': 264.43884434048664, 'p95': 311.0492056231144, 'p99': 454.7458098278767, 'max': 3888.4255494890062}

### Explicit sensitivities
- Requested 1000; statuses {'weak_spin': 568, 'ok': 277, 'ill_conditioned': 48, 'not_converged': 106, 'spin_at_bound': 1}
- <=10 cm: 328/1000; Wilson95 [0.2996080384525803, 0.35770836646645066]
- Fit ms {'median': 323.8040314754471, 'p90': 816.5847277268768, 'p95': 904.8763192375188, 'p99': 1011.3674373237881, 'max': 3237.1546239592135}
- Returned future-error m {'median': 0.18996441948794618, 'p90': 0.6645251289876444, 'p95': 0.8784167997800146, 'p99': 1.507140130654472, 'max': 13.52077331921799}
- Returned angular RMS rad {'median': 0.0011969050268564325, 'p90': 0.0014465711807271186, 'p95': 0.0015083602968185756, 'p99': 0.0016325098479153856, 'max': 0.0019136446202326482}
- Returned spin-error rad/s {'median': 138.27071249636947, 'p90': 265.9259576114636, 'p95': 308.72445688686526, 'p99': 454.74682977135836, 'max': 3888.4257056822075}

### Paired statistics

~~~json
{
  "n": 1000,
  "unpaired_rows": 0,
  "speedup_fd_time_over_sensitivity_time": {
    "median": 1.3245834450532525,
    "p90": 1.5060504046308245,
    "p95": 1.6034572672462042,
    "p99": 1.9358691848853968,
    "max": 3.3595877001154593
  },
  "median_speedup_case_bootstrap95": [
    1.3168612735900564,
    1.3312966322991262
  ],
  "mean_log_runtime_ratio": 0.284043860210312,
  "mean_log_runtime_ratio_case_bootstrap95": [
    0.27591020214449796,
    0.29247940394353245
  ],
  "joint_returned_accuracy_n": 1000,
  "joint_returned_speedup_fd_over_sensitivity": {
    "median": 1.3245834450532525,
    "p90": 1.5060504046308245,
    "p95": 1.6034572672462042,
    "p99": 1.9358691848853968,
    "max": 3.3595877001154593
  },
  "future_error_difference_fd_minus_sensitivity_m": {
    "median": -1.584466980102811e-07,
    "p90": 9.774895181845772e-05,
    "p95": 0.0006132420921411469,
    "p99": 0.022422626473704105,
    "max": 0.302602993511782
  },
  "median_error_difference_case_bootstrap95": [
    -5.185024957859996e-07,
    4.47534469205646e-08
  ],
  "error_wins_tolerance_1um": {
    "sensitivity": 408,
    "finite_difference": 449,
    "tie": 143
  },
  "discordant_success_counts": {
    "finite_difference_only_success": 0,
    "sensitivity_only_success": 1
  },
  "success_rate_difference_sensitivity_minus_fd_case_bootstrap95": [
    0.0,
    0.003
  ],
  "bootstrap_resamples": 2000,
  "bootstrap_unit": "paired launch case within this condition; case-sampling, not timing repeatability"
}
~~~

## Convergence plot interpretation

Each condition has convergence.png and thresholds.png. Curves show current accepted states (not best future truth), with terminal hold after solver stop. Medians and p10-p90 bands include failed/invalid-range trajectories; no estimate exists before the first saved state. Sample counts are displayed and every-grid counts preserved in summary.json.

Threshold fractions are NOT cumulative attainment; they can fall. Failed terminal fits never count as threshold hits, but remain in denominators. Future hits require positive range. Bearing RMS <=0.001 rad is not a physical-accuracy criterion. Traced clocks include passive recording overhead; untraced timing statistics are separate.

Bootstrap intervals resample paired launch cases within each condition; they are not timing-repeatability intervals. Conditions reuse launch states and must not be pooled as independent cases.
