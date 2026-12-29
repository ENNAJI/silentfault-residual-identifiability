"""Style commun des figures (corrections V9) : police Arial-compatible, polices TrueType incorporées (pas de Type 3),
corps minimal de 7 pt à la taille finale (largeur 6,5 in = largeur de texte), lettres de panneau (a), (b)…"""
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.figure import Figure
from matplotlib.text import Text

MIN_PT = 7.0
plt.rcParams.update({
    'font.family': 'Liberation Sans', 'font.size': 8, 'axes.titlesize': 8.5, 'axes.labelsize': 8,
    'xtick.labelsize': 7.5, 'ytick.labelsize': 7.5, 'legend.fontsize': 7, 'legend.handlelength': 2.2,
    'pdf.fonttype': 42, 'ps.fonttype': 42, 'svg.fonttype': 'none',
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True,
    'grid.color': '#e4e3dd', 'grid.linewidth': 0.6, 'lines.linewidth': 1.6, 'axes.titleweight': 'normal',
    'savefig.dpi': 600, 'figure.dpi': 100,
})
_orig = Figure.savefig


# Libellés propres à la cellule (X1-c V12, AIRCRAFT=t28) : l'aile volante X8 a deux élevons, le T-28 des ailerons,
# une profondeur et une direction ; le jam d'élevon des campagnes devient l'aileron gauche bloqué.
import os as _os
_RELABEL = [('neutral point (aerodynamic centre, foyer)', 'neutral point (wing and horizontal tail)'), ('elevon trim', 'elevator trim'), ('elevons neutral', 'elevator neutral'), ('Skywalker X8', 'Carbon Z T-28'), ('flying wing', 'airplane'), ('Flying wing', 'Airplane'),
            ('elevon jam', 'aileron jam'), ('elevons', 'ailerons'), ('Elevons', 'Ailerons'), ('elevon', 'aileron'),
            ('Elevon', 'Aileron'), ('ELEVON', 'AILERON'), ('X8', 'T-28')] \
    if _os.environ.get('AIRCRAFT', 'x8').lower() == 't28' else []


def relabel(s):
    for a, b in _RELABEL:
        s = s.replace(a, b)
    return s


def _prepare(fig):
    if getattr(fig, '_styled', False):
        return
    fig._styled = True
    if _RELABEL:
        for t in fig.findobj(Text):
            if t.get_text():
                t.set_text(relabel(t.get_text()))
    for t in fig.findobj(Text):
        if t.get_text() and t.get_fontsize() < MIN_PT:
            t.set_fontsize(MIN_PT)
    axes = [a for a in fig.axes if a.axison and a.get_label() != '<colorbar>' and not getattr(a, '_no_letter', False)]
    if len(axes) > 1 and not getattr(fig, '_no_letters', False):
        for i, a in enumerate(sorted(axes, key=lambda a: (-round(a.get_position().y1, 2), a.get_position().x0))):
            a.text(-0.02, 1.02, f'({chr(97 + i)})', transform=a.transAxes, ha='right', va='bottom',
                   fontsize=8.5, fontweight='bold')
    # mise en page refaite après l'ajout des lettres (sinon elles sont rognées en haut de figure)
    if not getattr(fig, '_keep_layout', False) and not getattr(fig.get_layout_engine(), '_constrained', False) \
            and type(fig.get_layout_engine()).__name__ != 'ConstrainedLayoutEngine':
        try:
            fig.tight_layout(rect=getattr(fig, '_rect', (0, 0, 1, 1)))
        except Exception:
            pass


def savefig(self, *a, **k):
    _prepare(self)
    k.pop('bbox_inches', None)  # largeur fixe = largeur de texte : pas de recadrage (évite les mises à l'échelle variables)
    return _orig(self, *a, **k)


Figure.savefig = savefig
