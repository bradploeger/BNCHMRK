"""When does a building swallow a satellite? Times the fade of one satellite's L5 signal, in 20-second blocks.

    python3 occult.py <session folder> G30 14:25      (start here, Eastern time)

Fade: the first of two blocks in a row at least 3 dB below the level of the first three minutes after the start.
Cliff: the first block below 30 dB. Lock lost: the first block in which the phone's carrier slips 3 times or more.
Shelf: the longest run of blocks, between fade and cliff, that stays within 1.0 dB. It uses the phone's file alone.
"""
import sys
import numpy as np
from load import phone
F, name = sys.argv[1].rstrip('/') + '/', sys.argv[2]
key = (name[0], int(name[1:]), 5)
W = phone(F + 'gnss_raw.txt')
h, m = map(int, sys.argv[3].split(':'))
eastern = lambda w: (w['tow'] - 18 - 5 * 3600) % 86400        # GPS time to Eastern Standard
B = {}
for w in W:
    if eastern(w) < h * 3600 + m * 60 or key not in w['ch']:
        continue
    c = w['ch'][key]
    B.setdefault(int(eastern(w) // 20), []).append((c['cn'], bool(c['slip'])))
k = np.array(sorted(x for x in B if len(B[x]) >= 10)); cn = np.array([np.median([a for a, _ in B[x]]) for x in k]); sl = np.array([sum(s for _, s in B[x]) for x in k])
hm = lambda x: '%d:%02d:%02d' % ((x * 20) // 3600, (x * 20) // 60 % 60, (x * 20) % 60)
level = np.median(cn[:9])
low = cn <= level - 3
fade = next((i for i in range(len(k) - 1) if low[i] and low[i + 1]), None)
cliff = next((i for i in range(len(k)) if cn[i] < 30), None)
lost = next((i for i in range(len(k)) if sl[i] >= 3), None)
print('steady level %.1f dB' % level)
for n, i in (('fade', fade), ('cliff', cliff), ('lock lost', lost)):
    print('%-10s' % n, hm(k[i]) if i is not None else 'never')
if fade is not None and cliff is not None:
    best = (0, 0)
    for i in range(fade, cliff):
        j = i
        while j + 1 < cliff and np.ptp(cn[i:j + 2]) <= 1.0:
            j += 1
        best = max(best, (j - i + 1, -i))
    print('shelf      %d s, from %s at %.1f dB' % (best[0] * 20, hm(k[-best[1]]), cn[-best[1]]))
    for i in range(max(0, fade - 6), min(len(k), cliff + 8)):
        print('  ', hm(k[i]), '%.1f dB' % cn[i], 'slips', sl[i])
