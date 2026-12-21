"""analisi.pdf (A4) dai grafici di questa cartella. Solo matplotlib."""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.font_manager import FontProperties
from matplotlib.textpath import TextPath

HERE = Path(__file__).resolve().parent
W, H, MX, MT, MB = 8.27, 11.69, 0.8, 0.8, 0.8          # pollici
TW = W - 2 * MX
INK, MUTED, LINE = "#191919", "#666666", "#cccccc"
plt.rcParams.update({"pdf.fonttype": 42, "font.family": "DejaVu Sans"})


class Doc:
    def __init__(self, pdf):
        self.pdf, self.fig, self.y, self.page = pdf, None, 0, 0
        self.new()

    def new(self):
        self.close()
        self.page += 1
        self.fig = plt.figure(figsize=(W, H))
        self.y = MT
        self.fig.text(.5, .4 / H, str(self.page), ha="center", fontsize=8, color=MUTED)

    def close(self):
        if self.fig is not None:
            self.pdf.savefig(self.fig)
            plt.close(self.fig)
            self.fig = None

    def room(self, h):
        if self.y + h > H - MB:
            self.new()

    def put(self, x, text, size, **kw):
        self.fig.text((MX + x) / W, 1 - self.y / H, text, fontsize=size, va="top", color=kw.pop("color", INK), **kw)

    @staticmethod
    def wrap(text, size, width, weight="normal"):
        font, lines, cur = FontProperties(family="DejaVu Sans", size=size, weight=weight), [], ""
        for word in text.split():
            trial = f"{cur} {word}".strip()
            if cur and TextPath((0, 0), trial, prop=font).get_extents().width / 72 > width:
                lines.append(cur)
                cur = word
            else:
                cur = trial
        return lines + [cur]

    def para(self, text, size=9.5, bullet=False, color=INK, weight="normal", after=.09):
        indent = .18 if bullet else 0
        lines = self.wrap(text, size, TW - indent, weight)
        step = size * 1.45 / 72
        self.room(step * len(lines))
        if bullet:
            self.put(.02, "•", size)
        for line in lines:
            self.put(indent, line, size, color=color, fontweight=weight)
            self.y += step
        self.y += after

    def title(self, text):
        self.room(.5)
        self.put(0, text, 18, fontweight="bold")
        self.y += .42

    def head(self, text, keep=1.0):
        self.room(.45 + keep)
        self.y += .1
        self.put(0, text, 12.5, fontweight="bold")
        self.y += .33

    def image(self, name):
        img = plt.imread(HERE / name)
        h = TW * img.shape[0] / img.shape[1]
        self.room(h)
        ax = self.fig.add_axes([MX / W, 1 - (self.y + h) / H, TW / W, h / H])
        ax.imshow(img, interpolation="none")
        ax.axis("off")
        self.y += h + .14

    def table(self, rows, widths, size=8.5):
        for i, row in enumerate(rows):
            weight = "bold" if i == 0 else "normal"
            cells = [self.wrap(c, size, w * TW - .1, weight) for c, w in zip(row, widths)]
            step = size * 1.45 / 72
            h = step * max(len(c) for c in cells) + .07
            self.room(h)
            x = 0
            for cell, w in zip(cells, widths):
                top = self.y
                for line in cell:
                    self.put(x, line, size, fontweight=weight)
                    self.y += step
                self.y = top
                x += w * TW
            self.y += h
            self.fig.add_artist(plt.Line2D([MX / W, (W - MX) / W], [1 - (self.y - .035) / H] * 2,
                                           color=INK if i == 0 else LINE, lw=.6, transform=self.fig.transFigure))
        self.y += .12


with PdfPages(HERE / "analisi.pdf", metadata={"Title": "Prime prove GNSS RTK in campo, 21/12/2026"}) as pdf:
    d = Doc(pdf)
    d.title("Prime prove GNSS RTK in campo")
    d.para("u-blox ZED-F9P con correzioni NTRIP, prove statiche del 21/12/2026", 10, color=MUTED, after=.2)

    d.head("Sintesi")
    d.para("Con l'antenna sul tetto il ricevitore raggiunge RTK fixed in pochi secondi e resta entro 1 cm da fermo. "
           "A terra, con segnale debole, non ha mai raggiunto il fixed. Verdetti della prova completa (punto P2):")
    d.table([["Verdetto", "Esito", "Dati"],
             ["Ripetibilità", "OK", "fixed 10 volte su 10 in 4-7 s; riavvio più lontano 0,5 cm"],
             ["Precisione", "NON VALUTABILE", "95 % entro 0,9 cm in orizzontale (soglia 3 cm), ma 16 campioni indipendenti su almeno 20"],
             ["Accuratezza", "NON VALUTABILE", "nessun punto di coordinate note (points.yaml)"]],
            [.2, .2, .6])
    d.para("Le soglie dei verdetti in check.yaml sono proposte non ancora confermate. Tutti gli errori qui sotto sono "
           "rispetto alla media della sessione: misurano la precisione, non l'accuratezza.", color=MUTED)

    d.head("Come sono state fatte le prove")
    for t in ["ZED-F9P, firmware HPG 1.51, collegato a un Raspberry Pi 5 e letto dal PC attraverso un ponte SSH.",
              "Branch gnss-check, commit e5989e6. Correzioni di rete (NTRIP), base a circa 0,6 km (può essere una stazione virtuale).",
              "P1 a terra, antenna a 0,50 m, prova rapida. P2 su un tetto, antenna a 0,80 m, prova rapida e completa.",
              "Prova completa: S2 da fermo (12 minuti), S3 con 10 riavvii del ricevitore, S4 con 60 s senza correzioni.",
              "L'uscita UART1 del ricevitore è stata spenta a mano in RAM (vedi Problemi trovati)."]:
        d.para(t, bullet=True, after=.04)

    d.head("Segnale: terra contro tetto", keep=4.6)
    d.image("5_segnale_terra_tetto.png")
    d.para("I satelliti usati passano da 14-15 a circa 30. Quasi tutti i segnali salgono di 12-18 dB. Fa eccezione GPS L2, "
           "che sale di 1 dB (GLONASS L2 di 6) e sul tetto resta 12 dB sotto GPS L1. Può dipendere dall'antenna, ma è "
           "un'ipotesi: il codice sull'etichetta non è ancora noto.")

    d.head("La prova completa nel tempo", keep=4.4)
    d.image("1_prova_completa.png")
    d.para("Gli errori di metri compaiono solo subito dopo un riavvio e quando il fixed cade per mancanza di correzioni. "
           "I satelliti usati restano fra 27 e 31, a parte i cali istantanei ai riavvii.")

    d.head("Da fermo, in fixed", keep=4.2)
    d.image("3_dispersione_fixed.png")
    d.table([["minuti", "media E [cm]", "media N [cm]", "media U [cm]", "R95 oriz. [cm]", "satelliti"],
             ["0-2", "-0,47", "-0,24", "+0,81", "1,72", "30,2"], ["2-4", "+0,16", "-0,06", "-0,60", "0,53", "30,4"],
             ["4-6", "+0,29", "+0,10", "+0,38", "0,65", "30,5"], ["6-8", "+0,11", "-0,16", "+0,01", "0,70", "29,7"],
             ["8-10", "-0,09", "+0,15", "+0,17", "0,72", "29,2"], ["10-12", "0,00", "+0,22", "-0,77", "0,81", "27,7"]],
            [.14, .17, .17, .17, .19, .16])
    for t in ["Sull'intera fase: CEP50 0,36 cm, R95 0,9 cm, 95 % in verticale 1,5 cm, tempo di correlazione 44 s.",
              "La parte peggiore è lo scostamento di circa 2 cm fra 30 e 45 s dall'inizio; dopo, l'R95 di ogni blocco sta sotto 1 cm.",
              "Precisione dichiarata (hAcc): 1,4 cm in orizzontale, contiene il 99 % dei punti (prudente). In verticale 1,0 cm, "
              "ne contiene l'81 % (ottimistica).",
              "La sessione rapida, pochi minuti prima, differisce di 0,66 cm in orizzontale e 0,25 cm in quota."]:
        d.para(t, bullet=True, after=.04)

    d.head("Riavvii", keep=3.7)
    d.image("2_riavvii_tetto_terra.png")
    d.para("Sono riavvii \"a caldo\" (CFG-RST del solo motore GNSS, effemeridi conservate): i 4-7 s non valgono per "
           "un'accensione da spento. A terra, in 60 s, il ricevitore è rimasto in float con precisione dichiarata di decimetri.")

    d.head("Senza correzioni", keep=3.7)
    d.image("4_senza_correzioni.png")
    d.para("Il fixed regge 59 s con errore massimo di 1,6 cm, mentre hAcc cresce da 1,4 a 2,7 cm. Poi la soluzione "
           "decade, l'errore arriva a circa 1 m, e il fixed torna circa 3 s dopo il ripristino. Il limite a circa 60 s è "
           "probabilmente l'età massima delle correzioni accettata dal ricevitore (non verificato). Prova fatta da fermo.")

    d.head("Problemi trovati, da correggere", keep=2.0)
    for t in ["Blocca le prove: l'uscita UART1 (38400 baud, NMEA e UBX) si satura a 5 Hz, il ricevitore esaurisce la memoria "
              "di trasmissione (MON-COMMS mem=1, alloc=1) e scarta NAV-SIG, NAV-SAT e RXM-RAWX anche su USB. Il doctor lo "
              "riporta come \"0 satelliti con due bande\". f9p_settings deve spegnere UART1.",
              "gnss check non ha --target: per il ricevitore sul Pi serve il ponte sim/tools/gnss_pi_bridge.py.",
              "Report: nella carta del cielo GPS, GLONASS e Galileo hanno la stessa lettera G; la riga di S4 fa leggere i "
              "72 cm come errore con fixed; compare \"None°\" per l'orientamento; nel grafico nel tempo manca l'etichetta S3."]:
        d.para(t, bullet=True, after=.04)

    d.head("Limiti e prossimi passi", keep=1.6)
    for t in ["Una sola giornata e, per il tetto, quasi la stessa geometria dei satelliti: serve un altro giorno.",
              "La campagna chiede un secondo punto e altre due sessioni valide su P2.",
              "Per l'accuratezza servono le coordinate note dei punti; poi si rianalizzano le sessioni già fatte.",
              "Per la precisione: --check-config deploy/hil/gnss/check_long.yaml (30 minuti da fermo).",
              "Controllare il codice dell'antenna, per capire se copre bene L2.",
              "Nessuna prova in movimento (D1-D4 non ancora implementate)."]:
        d.para(t, bullet=True, after=.04)

    d.head("Sessioni", keep=2.4)
    d.table([["Sessione 20261221_", "Prova", "Esito"],
             ["153435_SIM_sim", "simulazione", "ok"], ["155503_doctor", "doctor", "fallito per un difetto del ponte, poi corretto"],
             ["155526_doctor", "doctor, a terra", "ok, segnale debole"], ["155902_P1", "rapida, a terra", "non partita: UART1"],
             ["160538_P1", "rapida, a terra", "mai fixed"], ["162150_doctor", "doctor, tetto", "ok"],
             ["162306_P2", "rapida, tetto", "fixed, 3 riavvii su 3"], ["162728_P2", "completa, tetto", "vedi sopra"]],
            [.3, .22, .48])
    d.para("I dati grezzi contengono le coordinate e non sono nel repository. Grafici e PDF mostrano solo scostamenti. "
           "Si rigenerano con segnali.py, plot.py e make_pdf.py in questa cartella.", color=MUTED)
    d.close()
print("ok")
