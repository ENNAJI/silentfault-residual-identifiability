"""Recoupement textuel entre manuscrits : part des séquences de 6 mots du texte A présentes dans le texte B
(corps du texte, références et commentaires exclus). Usage : python3 recoupement.py A.md B.md [...]"""
import re
import sys


def body(p):
    s = open(p, encoding='utf-8').read()
    s = re.sub(r'<!--.*?-->', ' ', s, flags=re.S)
    i = s.find('## 1. Introduction')
    j = min([k for k in (s.find('## Declarations'), s.find('## Author Contributions'), s.find('## References')) if k > 0] or [len(s)])
    s = s[i:j]
    s = re.sub(r'\[[0-9, –-]+\]', ' ', s)
    s = re.sub(r'[^A-Za-z ]+', ' ', s).lower()
    return s.split()


def shingles(w, n=6):
    return {' '.join(w[i:i + n]) for i in range(len(w) - n + 1)}


files = sys.argv[1:]
W = {f: body(f) for f in files}
S = {f: shingles(W[f]) for f in files}
for a in files:
    for b in files:
        if a < b:
            inter = len(S[a] & S[b])
            print(f"{a.split('/')[-1]} ({len(W[a])} mots) / {b.split('/')[-1]} ({len(W[b])} mots) : "
                  f"{100 * inter / len(S[a]):.1f} % de A dans B, {100 * inter / len(S[b]):.1f} % de B dans A")
