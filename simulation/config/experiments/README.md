# Frozen mapping experiment profiles

`real_improved_frozen.json` is the protected real-robot reference.  The
simulator baseline is `sim_factor_legacy.json`; it points to the archived
factor implementation so later changes in the current mapper cannot silently
change the baseline.  Every experiment must copy its selected profile and
record the source revision, input run, and all metrics in its output folder.
