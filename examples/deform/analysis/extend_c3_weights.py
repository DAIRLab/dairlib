#!/usr/bin/env python3
"""T-060: give C3's weight lists for the planning LCS (row 0) entries for a 5th
ground contact.  Usage: extend_c3_weights.py <elastoplastic_sc3_options.yaml>
[entries]; entries is 4 per contact, 24 by default (T-079: 40 with a wall)."""
import re
import sys

s = open(sys.argv[1]).read()
size = int(sys.argv[2]) if len(sys.argv) > 2 else 24
for key in ("g_lambda_list", "g_eta_list", "u_lambda_list", "u_eta_list"):
    m = re.search(rf"(?m)^{key}: \[\s*\[[^\]]*", s)
    values = re.sub(r"#.*", "", m.group(0).split("[", 2)[2])
    v = [x for x in re.split(r"[,\s]+", values) if x]
    assert len(v) in (20, 24, size), (key, len(v))
    if len(v) < size:
        s = s[:m.end()] + ", " + ", ".join(v[-1:] * (size - len(v))) + s[m.end():]
open(sys.argv[1], "w").write(s)
