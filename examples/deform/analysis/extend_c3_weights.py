#!/usr/bin/env python3
"""T-060: give C3's weight lists for the planning LCS (row 0) entries for a 5th
ground contact.  Usage: extend_c3_weights.py <elastoplastic_sc3_options.yaml>"""
import re
import sys

s = open(sys.argv[1]).read()
for key in ("g_lambda_list", "g_eta_list", "u_lambda_list", "u_eta_list"):
    m = re.search(rf"(?m)^{key}: \[\s*\[[^\]]*", s)
    values = re.sub(r"#.*", "", m.group(0).split("[", 2)[2])
    v = [x for x in re.split(r"[,\s]+", values) if x]
    assert len(v) in (20, 24), (key, len(v))
    if len(v) == 20:
        s = s[:m.end()] + ", " + ", ".join(v[-4:]) + s[m.end():]
open(sys.argv[1], "w").write(s)
