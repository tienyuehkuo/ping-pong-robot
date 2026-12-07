# Trust-region conditioning diagnostic

Finite hypothesis: short exact arcs may fail because fixed initial trust-region scales poorly balance depth/velocity/spin sensitivities. Compare opt-in Jacobian-column scaling against existing fixed physical scaling; same seed, objective, priors, bounds, two-stage logic, and full physics. No new sensor information; not a cure for information ambiguity.

Freeze30launches seed20261218, sixconditions: originalfive plus100ms13exact; methodsRK4reference,currentadaptive,Jac-scaledadaptive. Total540fits, single-threaded rotatingorder. Keep all failures, forecast200ms via commonRK4. Advance only if no lower10cm successes/no morefailures/no p95error above max(1.1*current,current+.01m) in anycondition, and some strictsuccess or latencygain. Otherwise rejectgeneralreplacement; no scalegrid. Independent validation if eligible uses newseed20261219,100launches. No defaultchanges.
