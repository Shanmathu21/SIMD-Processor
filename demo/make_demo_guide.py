# make_demo_guide.py - builds the beamforming demo guide (PDF) from the results in demo/out
# usage: python make_demo_guide.py <demo/out> <output.pdf>
import sys, os, math
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.lib import colors
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.enums import TA_CENTER
from reportlab.platypus import (BaseDocTemplate, PageTemplate, Frame, Paragraph, Spacer, Table, TableStyle,
                                Image, PageBreak, Preformatted, CondPageBreak, KeepTogether)
from reportlab.platypus.tableofcontents import TableOfContents
from reportlab.graphics.shapes import Drawing, Rect, String, Line, Polygon, Circle, Wedge
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfbase.pdfmetrics import registerFontFamily
from reportlab.lib.utils import ImageReader

OUTDIR = sys.argv[1]      # demo/out with sceneA/B/C
PDF = sys.argv[2]

F = "C:/Windows/Fonts/"
for n, f in [("UI", "segoeui.ttf"), ("UI-B", "segoeuib.ttf"), ("UI-I", "segoeuii.ttf"), ("Mono", "consola.ttf"), ("Mono-B", "consolab.ttf")]:
    pdfmetrics.registerFont(TTFont(n, F + f))
registerFontFamily("UI", normal="UI", bold="UI-B", italic="UI-I", boldItalic="UI-B")
registerFontFamily("Mono", normal="Mono", bold="Mono-B", italic="Mono", boldItalic="Mono-B")

INK = colors.HexColor("#1f2933"); MUTED = colors.HexColor("#52606d"); ACCENT = colors.HexColor("#1d4e89")
LIGHT = colors.HexColor("#e8eef6"); GREEN = colors.HexColor("#2f7d32"); LGREEN = colors.HexColor("#e6f2e6")
AMBER = colors.HexColor("#fff4dc"); AMBER_B = colors.HexColor("#c98a00"); GRID = colors.HexColor("#c5ced8")
RED = colors.HexColor("#c0392b")
BEAMC = [colors.HexColor(c) for c in ("#1f77b4", "#ff7f0e", "#2ca02c", "#d62728")]

ss = {}
ss["body"] = ParagraphStyle("body", fontName="UI", fontSize=10, leading=14.5, textColor=INK, spaceAfter=6)
ss["small"] = ParagraphStyle("small", parent=ss["body"], fontSize=8.5, leading=11.5, textColor=MUTED)
ss["cell"] = ParagraphStyle("cell", fontName="UI", fontSize=8.8, leading=11.5, textColor=INK)
ss["cellb"] = ParagraphStyle("cellb", parent=ss["cell"], fontName="UI-B")
ss["head"] = ParagraphStyle("head", parent=ss["cell"], fontName="UI-B", textColor=colors.white)
ss["h1"] = ParagraphStyle("h1", fontName="UI-B", fontSize=18, leading=23, textColor=ACCENT, spaceAfter=10)
ss["h2"] = ParagraphStyle("h2", fontName="UI-B", fontSize=12.5, leading=16, textColor=INK, spaceBefore=10, spaceAfter=5)
ss["bullet"] = ParagraphStyle("bullet", parent=ss["body"], leftIndent=14, bulletIndent=3, spaceAfter=3)
ss["code"] = ParagraphStyle("code", fontName="Mono", fontSize=8.3, leading=10.8, textColor=INK,
                            backColor=colors.HexColor("#f4f6f8"), borderPadding=(5, 6, 5, 6),
                            leftIndent=4, rightIndent=4, spaceBefore=4, spaceAfter=8)
ss["cmd"] = ParagraphStyle("cmd", parent=ss["code"], fontName="Mono-B", fontSize=10, leading=13,
                           backColor=colors.HexColor("#1f2933"), textColor=colors.HexColor("#e6edf3"))
ss["caption"] = ParagraphStyle("caption", parent=ss["small"], alignment=TA_CENTER, spaceBefore=3, spaceAfter=10)
ss["note"] = ParagraphStyle("note", parent=ss["body"], backColor=AMBER, borderColor=AMBER_B, borderWidth=0.6,
                            borderPadding=(6, 8, 6, 8), spaceBefore=6, spaceAfter=10, leftIndent=4, rightIndent=4)
ss["key"] = ParagraphStyle("key", parent=ss["body"], backColor=LIGHT, borderColor=ACCENT, borderWidth=0.6,
                           borderPadding=(6, 8, 6, 8), spaceBefore=6, spaceAfter=10, leftIndent=4, rightIndent=4)
ss["say"] = ParagraphStyle("say", parent=ss["body"], backColor=LGREEN, borderColor=GREEN, borderWidth=0.6,
                           borderPadding=(6, 8, 6, 8), spaceBefore=6, spaceAfter=10, leftIndent=4, rightIndent=4,
                           fontName="UI-I")
ss["toc"] = ParagraphStyle("toc", fontName="UI", fontSize=10.5, leading=17, textColor=INK, leftIndent=8)

story = []
P = lambda t, s="body": Paragraph(t, ss[s])
def B(items):
    for t in items: story.append(Paragraph(t, ss["bullet"], bulletText="•"))
def N(items):
    for i, t in enumerate(items, 1): story.append(Paragraph(t, ss["bullet"], bulletText="%d." % i))
def H1(t, newpage=True):
    if newpage: story.append(PageBreak())
    p = Paragraph(t, ss["h1"]); p._toc = t; story.append(p)
def H2(t):
    story.append(CondPageBreak(32 * mm)); story.append(P(t, "h2"))
def CODE(t, st="code"):
    """code / command block: Preformatted inside a shaded one-cell table"""
    style = ParagraphStyle("pre_" + st, parent=ss[st], backColor=None, borderPadding=0, leftIndent=0, rightIndent=0,
                           spaceBefore=0, spaceAfter=0)
    bg = colors.HexColor("#1f2933") if st == "cmd" else colors.HexColor("#f4f6f8")
    t_ = Table([[Preformatted(t, style)]], colWidths=[174 * mm])
    t_.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), bg), ("LEFTPADDING", (0, 0), (-1, -1), 7),
                            ("RIGHTPADDING", (0, 0), (-1, -1), 7), ("TOPPADDING", (0, 0), (-1, -1), 5),
                            ("BOTTOMPADDING", (0, 0), (-1, -1), 6), ("BOX", (0, 0), (-1, -1), 0.4, GRID)]))
    story.append(t_); story.append(Spacer(1, 7))
def SAY(t): story.append(P("<b>Say:</b> " + t, "say"))
def TBL(rows, widths, head=True, bold_first=False):
    data = [[Paragraph(str(c), ss["head"] if (head and i == 0) else (ss["cellb"] if (bold_first and j == 0) else ss["cell"]))
             for j, c in enumerate(r)] for i, r in enumerate(rows)]
    t = Table(data, colWidths=[w * mm for w in widths], repeatRows=1 if head else 0)
    st = [("VALIGN", (0, 0), (-1, -1), "TOP"), ("GRID", (0, 0), (-1, -1), 0.4, GRID),
          ("TOPPADDING", (0, 0), (-1, -1), 3.5), ("BOTTOMPADDING", (0, 0), (-1, -1), 3.5),
          ("LEFTPADDING", (0, 0), (-1, -1), 4.5), ("RIGHTPADDING", (0, 0), (-1, -1), 4.5)]
    if head: st.append(("BACKGROUND", (0, 0), (-1, 0), ACCENT))
    for i in range(1 if head else 0, len(rows)):
        if i % 2 == 0: st.append(("BACKGROUND", (0, i), (-1, i), colors.HexColor("#f5f7fa")))
    t.setStyle(TableStyle(st)); story.append(t); story.append(Spacer(1, 7))
def IMG(path, width_mm, caption=None):
    w, h = ImageReader(path).getSize(); wd = width_mm * mm
    items = [Image(path, width=wd, height=wd * h / w)]
    if caption: items.append(P(caption, "caption"))
    story.append(KeepTogether(items))

def arrow(d, x1, y1, x2, y2, col=INK, w=1.1, dash=None):
    d.add(Line(x1, y1, x2, y2, strokeColor=col, strokeWidth=w, strokeDashArray=dash))
    a = math.atan2(y2 - y1, x2 - x1); L = 6
    d.add(Polygon([x2, y2, x2 - L * math.cos(a - 0.4), y2 - L * math.sin(a - 0.4),
                   x2 - L * math.cos(a + 0.4), y2 - L * math.sin(a + 0.4)], fillColor=col, strokeColor=col))

def box(d, x, y, w, h, title, sub=None, fill=LIGHT, stroke=ACCENT):
    d.add(Rect(x, y, w, h, rx=4, ry=4, fillColor=fill, strokeColor=stroke, strokeWidth=0.8))
    d.add(String(x + w / 2, y + h - 14, title, fontName="UI-B", fontSize=8.5, textAnchor="middle", fillColor=INK))
    if sub:
        for i, s in enumerate(sub.split("\n")):
            d.add(String(x + w / 2, y + h - 26 - 9.5 * i, s, fontName="UI", fontSize=7, textAnchor="middle", fillColor=MUTED))

# ---------------------------------------------------------------- scene drawing
def scene_drawing():
    W, H = 174 * mm, 88 * mm
    d = Drawing(W, H)
    cx, cy, R = W / 2, 34, 175
    # antennas
    for k in range(8):
        x = cx - 52 + k * 15
        d.add(Line(x, cy - 4, x, cy + 8, strokeColor=INK, strokeWidth=1.2))
        d.add(Polygon([x - 4, cy + 8, x + 4, cy + 8, x, cy + 14], fillColor=INK, strokeColor=INK))
    d.add(Rect(cx - 60, cy - 14, 120, 10, fillColor=LIGHT, strokeColor=ACCENT))
    d.add(String(cx, cy - 11.5, "8 antennas, half a wavelength apart", fontName="UI", fontSize=6.5, textAnchor="middle", fillColor=INK))
    d.add(String(cx, cy - 26, "(the angle is measured from straight up: 0 deg)", fontName="UI-I", fontSize=6.5, textAnchor="middle", fillColor=MUTED))
    srcs = [(-45, "user 0", BEAMC[0]), (-15, "user 1", BEAMC[1]), (10, "user 2", BEAMC[2]), (40, "user 3", BEAMC[3]), (25, "JAMMER", RED)]
    for ang, name, col in srcs:
        a = math.radians(90 - ang)
        x2, y2 = cx + R * math.cos(a), cy + 14 + R * math.sin(a) * 0.55
        dash = (3, 2) if name == "JAMMER" else None
        arrow(d, x2, y2, cx + 0.12 * (x2 - cx), cy + 18, col, 1.0, dash)
        if name == "JAMMER":
            d.add(Circle(x2, y2, 9, fillColor=colors.HexColor("#fde2df"), strokeColor=RED))
            d.add(String(x2, y2 - 2.5, "!", fontName="UI-B", fontSize=9, textAnchor="middle", fillColor=RED))
        else:
            d.add(Circle(x2, y2, 8, fillColor=colors.white, strokeColor=col, strokeWidth=1.2))
            d.add(String(x2, y2 - 2.5, name[-1], fontName="UI-B", fontSize=8, textAnchor="middle", fillColor=col))
        lab = "%s  %+d deg" % (name, ang)
        d.add(String(x2, y2 + 12, lab, fontName="UI-B", fontSize=7, textAnchor="middle", fillColor=col))
    d.add(String(8, H - 12, "Scene A (default)", fontName="UI-B", fontSize=8.5, fillColor=INK))
    for i, t in enumerate(["4 users send QPSK data,", "each with a known pilot.", "1 jammer: strong noise,",
                           "10 dB above each user.", "Noise on every antenna."]):
        d.add(String(8, H - 26 - 10 * i, t, fontName="UI", fontSize=7.2, fillColor=MUTED))
    return d

def flow_drawing():
    W, H = 174 * mm, 52 * mm
    d = Drawing(W, H)
    y, h, w, g = 40, 62, 84, 13
    xs = [4 + i * (w + g) for i in range(5)]
    items = [("1. Make data", "gen_bf_data.py\n(Python, on the PC)\n-> bf_data.h", LIGHT, ACCENT),
             ("2. Build", "gcc -O2\nbf_prog.c + data\n-> bf_prog.elf", LIGHT, ACCENT),
             ("3. Run on Zybo", "bitstream + program\nARM feeds data,\nFPGA computes", AMBER, AMBER_B),
             ("4. UART output", "checks, beams,\ntimes -> board.txt", AMBER, AMBER_B),
             ("5. Check + plot", "plot_bf.py\nbit-exact check,\n3 figures", LGREEN, GREEN)]
    for x, (t, s, f, st) in zip(xs, items):
        box(d, x, y, w, h, t, s, f, st)
    for i in range(4):
        arrow(d, xs[i] + w, y + h / 2, xs[i + 1] - 1, y + h / 2)
    d.add(String(W / 2, 14, "All 5 steps run with ONE command:  .\\run_demo.bat   (about 1 minute)",
                 fontName="UI-B", fontSize=9, textAnchor="middle", fillColor=ACCENT))
    return d

def on_page(c, doc):
    c.saveState()
    if doc.page > 1:
        c.setFont("UI", 7.5); c.setFillColor(MUTED)
        c.drawString(18 * mm, 10 * mm, "Beamforming demo guide  |  SIMD Processor v2.8 on the Zybo")
        c.drawRightString(A4[0] - 18 * mm, 10 * mm, "page %d" % doc.page)
        c.setStrokeColor(GRID); c.setLineWidth(0.4); c.line(18 * mm, 13.5 * mm, A4[0] - 18 * mm, 13.5 * mm)
    c.restoreState()

class Doc(BaseDocTemplate):
    def __init__(self, fn, **kw):
        super().__init__(fn, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm, topMargin=16 * mm, bottomMargin=18 * mm, **kw)
        self.addPageTemplates([PageTemplate(id="p", frames=[Frame(self.leftMargin, self.bottomMargin, self.width, self.height)], onPage=on_page)])
    def afterFlowable(self, f):
        if hasattr(f, "_toc"): self.notify("TOCEntry", (0, f._toc, self.page))

A = lambda s, f: os.path.join(OUTDIR, s, f)

# ================================================================ cover
story.append(Spacer(1, 34 * mm))
story.append(Paragraph("Beamforming Demo Guide", ParagraphStyle("t", fontName="UI-B", fontSize=28, leading=34, textColor=ACCENT)))
story.append(Spacer(1, 3 * mm))
story.append(Paragraph("How to run the demo, how the test data is made, what the output means and what we achieved",
                       ParagraphStyle("st", fontName="UI", fontSize=13.5, leading=19, textColor=INK)))
story.append(Spacer(1, 8 * mm))
story.append(scene_drawing())
story.append(Spacer(1, 6 * mm))
story.append(P("<b>The demo in one sentence:</b> 8 antennas hear several people talking at the same time plus a jammer; "
               "our FPGA accelerator learns one 'beam' per person that hears only that person, and it does this "
               "<b>10–20× faster than the ARM</b> with results that are <b>identical to the last bit</b>.", "key"))
story.append(Spacer(1, 4 * mm))
TBL([["Board", "Digilent Zybo (original), SIMD Processor v2.8 bitstream (125 MHz)"],
     ["Folder", "Desktop\\SIMD-Processor-2.8-final\\SIMD-Processor-2.8-final\\demo"],
     ["Command", "<font face='Mono-B'>.\\run_demo.bat</font>  (scene A),  <font face='Mono-B'>.\\run_demo.bat -Scene B</font>"]],
    [28, 146], head=False, bold_first=True)

story.append(PageBreak())
story.append(P("Contents", "h1"))
toc = TableOfContents(); toc.levelStyles = [ss["toc"]]; story.append(toc)

# ================================================================ 1
H1("1. What the demo shows")
story.append(P("Imagine a base station with <b>8 antennas</b> in a row. Several users send data on the "
               "<b>same frequency at the same time</b>. A <b>jammer</b> sends strong noise to disturb them, and every "
               "antenna also picks up its own noise. On any single antenna, all of this is mixed together: the wanted "
               "user is about <b>11 dB weaker</b> than everything else, so it cannot be understood."))
story.append(P("<b>Beamforming</b> fixes this. Each antenna's signal is multiplied by a complex weight (a gain and a phase "
               "shift) and the 8 results are added. With the right 8 weights, signals from one direction add up "
               "(a <b>beam</b>) and signals from other directions cancel out (a <b>null</b>). One set of 8 weights per user "
               "gives one clean output per user."))
H2("How the weights are found: adaptive learning (Block-LMS)")
story.append(P("Nobody tells the system where the users are. Each user sends a short <b>pilot</b>: a sequence both sides "
               "know. The system compares each beam's output with that user's pilot and nudges the weights to reduce the "
               "difference. This is repeated block after block (32 samples per block, 150 blocks), and the error "
               "falls until the beam is locked on its user. This algorithm is called <b>complex Block-LMS</b>."))
CODE("for every block of 32 samples:\n"
     "    output   y = w^H x          (8 weights x 8 antennas, for every beam)\n"
     "    error    e = pilot - y\n"
     "    update   w = w + mu * sum(x * conj(e))\n"
     "all of this is matrix maths -> it runs on our 8x8 PE array")
H2("Why this is a good demo for our accelerator")
B(["All the work is <b>matrix multiplies</b>, which is exactly what our 8×8 PE array does.",
   "<b>Up to 8 beams are learned at the same time</b>, one per PE column, so all 64 multipliers do useful work.",
   "The hardware runs <b>all 150 blocks from one start command</b> (LOOP / WAIT / SIGNAL): the ARM only feeds data.",
   "It needs <b>no new hardware</b>: the same v2.8 bitstream as all our other tests."])

# ================================================================ 2
H1("2. Before the demo (check list)")
TBL([["#", "Check", "How"],
     ["1", "Board connected", "Zybo powered, USB cable in the <b>PROG/UART</b> micro-USB port"],
     ["2", "Jumper JP5 on JTAG", "otherwise the board boots its SD card instead"],
     ["3", "COM port", "Device Manager → Ports → 'USB Serial Port (COMxx)'. Our laptop: <b>COM26</b>. "
           "Different? add <font face='Mono'>-Port COMxx</font> to the commands"],
     ["4", "No serial terminal open", "close PuTTY / Tera Term / the Vitis terminal (they block the port)"],
     ["5", "Python ready", "<font face='Mono'>python -m pip install numpy matplotlib</font> (once)"],
     ["6", "Xilinx tools", "Vivado / Vitis 2020.1 in <font face='Mono'>D:\\Xilinx\\Downloads\\2020.1</font> "
           "(only gcc, xsct and hw_server are used; no Vitis IDE)"],
     ["7", "Dry run", "run scene A once before the audience arrives"]], [8, 42, 124])
story.append(P("<b>Which window?</b> Both work. In <b>PowerShell</b> the prompt starts with <font face='Mono'>PS C:\\...</font>; "
               "in <b>Command Prompt</b> it is just <font face='Mono'>C:\\...&gt;</font>. Always type "
               "<font face='Mono-B'>.\\run_demo.bat</font> (with the <font face='Mono'>.\\</font>): that works in both.", "note"))

# ================================================================ 3
H1("3. Running the demo, step by step")
story.append(flow_drawing())
story.append(P("Figure 2: what the one command does.", "caption"))
H2("Step 1: open a terminal in the demo folder")
CODE("cd C:\\Users\\<you>\\Desktop\\SIMD-Processor-2.8-final\\SIMD-Processor-2.8-final\\demo", "cmd")
H2("Step 2: scene A, the main demo (4 users + 1 jammer)")
CODE(".\\run_demo.bat", "cmd")
story.append(P("About 1 minute. The window shows <b>STEP 1</b> to <b>STEP 5</b>; at the end 3 plot windows open. "
               "Close them to finish."))
H2("Step 3: scene B, all 64 PEs (8 users, 20× faster)")
CODE(".\\run_demo.bat -Scene B", "cmd")
H2("Optional")
CODE(".\\run_demo.bat -Scene C                 # 2 stronger jammers and more noise\n"
     ".\\run_demo.bat -FromFile capture.mat    # your own MATLAB / SDR recording (section 4.4)\n"
     ".\\run_demo.bat -Scene B -SkipBoard      # no board: data + model plots only (backup)")
story.append(P("Everything is saved in <font face='Mono'>demo\\out\\sceneA\\</font> (or sceneB, sceneC, file): "
               "<font face='Mono'>board.txt</font> (the UART output) and the three figures "
               "<font face='Mono'>fig_patterns.png</font>, <font face='Mono'>fig_outputs.png</font>, "
               "<font face='Mono'>fig_learning.png</font>. You can open them again at any time."))

# ================================================================ 4
H1("4. How the test samples are generated")
story.append(P("The data comes from the Python script <font face='Mono'>sw\\bf\\gen_bf_data.py</font>. STEP 1 of the demo "
               "runs it for you. It builds a realistic radio scene, turns it into numbers our hardware can use, and "
               "also computes the exact answer the hardware must give."))
H2("4.1 What the script simulates")
TBL([["Part", "What it is (simple)"],
     ["Antenna array", "8 antennas in a line, half a wavelength apart. A signal from angle θ reaches each antenna "
                       "with a slightly different delay, i.e. a different phase. This 'phase pattern' (steering vector) is "
                       "what lets the beamformer tell directions apart."],
     ["Users", "each user sends random <b>QPSK</b> symbols (4 possible values: ±1 ±j) from its own angle. "
               "The symbols double as the user's known <b>pilot</b> for learning."],
     ["Jammer", "a strong noise-like signal with no pilot, from its own angle (default 10 dB above each user)."],
     ["Noise", "random noise on every antenna (default SNR 20 dB per user)."],
     ["Antenna signal", "x = sum of (each source × its steering vector) + noise, for every sample."]], [32, 142])
H2("4.2 How the numbers are prepared for the hardware")
B(["<b>Q15 fixed point:</b> every value becomes a 16-bit integer (value × 32768). Samples are scaled to a peak of 0.5 so "
   "nothing overflows.",
   "<b>Step size μ</b> = 1 / (block length × signal power): large enough to learn in about 70 blocks, small enough to be stable.",
   "<b>Block layout:</b> each block is 32 rows of 32 values, exactly as the DMA will copy it into BRAM A: "
   "rows 0–7 pilots (real), 8–15 antennas (imaginary), 16–23 antennas (real), 24–31 pilots (imaginary).",
   "<b>Bit-exact model:</b> the script runs the <i>same integer maths</i> as the hardware, so it knows the exact final "
   "weights in advance. It also runs a floating-point LMS and the ideal Wiener solution for comparison."])
story.append(P("It writes two files: <font face='Mono'>bf_data.h</font> (all blocks, built into the board program) and "
               "<font face='Mono'>bf_ref.npz</font> (the model results, used by the plot script)."))
H2("4.3 What STEP 1 prints (scene A)")
CODE("users [-45.0, -15.0, 10.0, 40.0] deg, jammers [25.0] deg, SNR 20 dB, jammer 10 dB above a user\n"
     "8 antennas, 4 beam(s), block 32 snapshots x 150 blocks, mu 0.140045 (Q15 4589)\n"
     "beam   NMSE last block (dB)          output SINR (dB)\n"
     "       fixed   float   Wiener        input   fixed   Wiener\n"
     "   0   -28.5   -28.5   -28.7         -11.1    28.4    28.6\n"
     "   1   -28.5   -28.5   -28.5         -11.1    28.4    28.6\n"
     "   ...")
B(["<b>NMSE</b>: how big the remaining error is (−28.5 dB = the error is about 700× smaller than the signal).",
   "<b>input SINR −11.1 dB</b>: on one antenna the user is 11 dB <i>below</i> the interference (unusable).",
   "<b>fixed 28.4 vs Wiener 28.6</b>: our 16-bit hardware maths gets within 0.2 dB of the best possible result."])
H2("4.4 Changing the scene, or using your own data")
TBL([["Option", "Meaning", "Example"],
     ["--users", "user angles in degrees (1 to 8 users = beams)", "--users=-60,-20,20,60"],
     ["--jammers", "jammer angles ('' = none)", "--jammers=25,-70"],
     ["--snr", "signal-to-noise of each user, dB", "--snr 15"],
     ["--jsr", "jammer power above one user, dB", "--jsr 15"],
     ["--block", "samples per block (8, 16, 24, 32)", "--block 16"],
     ["--blocks", "number of blocks (up to 255)", "--blocks 200"],
     ["--from-file", "use a MATLAB .mat or .npz recording", "--from-file capture.mat"]], [26, 82, 66])
story.append(P("The three demo scenes are just preset options: <b>A</b> = defaults, <b>B</b> = "
               "<font face='Mono'>--users=-60,-42,-25,-8,8,25,42,60 --jammers=</font>, <b>C</b> = "
               "<font face='Mono'>--jammers=25,-70 --jsr 15 --snr 15</font>. To try other options by hand:"))
CODE("cd ..\\sw\\bf\n"
     "python gen_bf_data.py --users=-50,0,50 --jammers=20 --snr 15 --plot     # model plots only")
story.append(P("<b>Your own recording</b> (e.g. from MATLAB or an SDR): save the antenna samples and the pilots, then run "
               "<font face='Mono'>.\\run_demo.bat -FromFile capture.mat</font>."))
CODE("% MATLAB: X = 8 x N complex (row m = antenna m), D = B x N complex (pilot of each beam, B <= 8)\n"
     "% user_deg, jam_deg: angles in degrees, optional (only used to mark the plots)\n"
     "save('capture.mat', 'X', 'D', 'user_deg', 'jam_deg', '-v7')")

# ================================================================ 5
H1("5. Understanding the board output")
story.append(P("STEP 4 shows what the board printed over the UART (also saved as <font face='Mono'>board.txt</font>). "
               "Here is what each part means, with the real scene-A output."))
H2("5.1 Start-up checks")
CODE("===== Adaptive beamforming: complex Block-LMS, 8 antennas, 4 beam(s) =====\n"
     "block 32 snapshots x 150 blocks, mu = 0.140045, 2048 bytes per block\n"
     "HWCFG 0x007d0208\n"
     "ARM reference vs Python model: PASS (bit-exact)")
B(["<b>HWCFG 0x007d0208</b>: the program asks the hardware who it is: 0x7D = 125 MHz, version 2, feature level 8 (v2.8).",
   "<b>ARM reference vs Python: PASS</b>: the ARM computes the same job in plain C first; it equals Python exactly, "
   "so we have a trustworthy reference to check the hardware against."])
H2("5.2 Learning, block by block (mode a: one program per block)")
CODE("block   error power / pilot power (dB) per beam          hw == ARM\n"
     "    0     0.0    0.0    0.0    0.0   yes\n"
     "   10    -5.7   -6.4   -6.1   -5.9   yes\n"
     "   50   -25.2  -24.5  -25.0  -24.5   yes\n"
     "  149   -28.7  -28.3  -28.5  -29.3   yes\n"
     "(a) per block vs ARM: PASS (0 of 150 blocks differ)")
B(["Each column is one beam. The error starts at 0 dB (knows nothing) and falls to about <b>−28 dB</b>: the beam has locked on.",
   "<b>hw == ARM: yes</b> on every block: after every one of the 150 blocks, the hardware's weights equal the ARM's bit for bit."])
H2("5.3 The stream (mode b: one start for all 150 blocks)")
CODE("   0  LOOP   150 times, body to 17, ping/pong A\n"
     "   1  WAIT   event 6 (DMA into A)\n"
     "   3  MMUL   C[0] = A[0] * B[0] Q15 TA PP\n"
     "   9  SIGNAL 0\n"
     "  15  VSUB   B[24] = A[384] - C[384]\n"
     "  18  END\n"
     "(b) stream: 150 SIGNALs, final W vs ARM: PASS\n"
     "final weights (stream) vs Python model: PASS (bit-exact)")
story.append(P("This is the 19-word program that <b>our hardware</b> runs: it loops 150 times, waits for each block from the DMA, "
               "does the matrix multiplies and copies, tells the ARM 'this buffer is free' (SIGNAL), and moves to the other "
               "half of the memory (ping/pong). The final weights equal both the ARM and Python."))
H2("5.4 The result: beams and nulls")
CODE("beam  user0 -45  user1 -15  user2 +10  user3 +40  jammer +25   SINR in -> out (dB)\n"
     "   0       0.0      -58.9      -66.6      -66.2       -52.1    -11.1 ->  28.4\n"
     "   1     -54.3        0.0      -65.2      -61.7       -51.4    -11.1 ->  28.4\n"
     "   2     -63.2      -63.1        0.0      -52.7       -57.4    -11.1 ->  28.7\n"
     "   3     -55.9      -68.0      -63.5        0.0       -52.7    -11.1 ->  28.5")
B(["Read one row = one beam. Its own user is at <b>0 dB</b> (kept at full strength).",
   "Every other user and the jammer are at <b>−51 to −68 dB</b>: 100,000 to 6,000,000 times weaker in power.",
   "<b>SINR −11.1 → +28.5 dB</b>: from 'cannot hear the user' to a very clean signal (a 40 dB improvement)."])
H2("5.5 Speed")
CODE("per block (32 snapshots, 4 beam(s))   time      vs ARM   interrupts   PL cycles\n"
     "ARM only                             72.25 us   1.00x\n"
     "(a) program per block, r/w read      25.36 us    2.85x      4.0          850\n"
     "(b) stream, one RUN                   6.89 us   10.48x      2.0          854 (incl. WAIT)")
B(["<b>ARM only</b>: the ARM Cortex-A9 doing everything in C (-O2).",
   "<b>(a)</b>: hardware, but the ARM starts it and reads results back after every block: 2.85×.",
   "<b>(b)</b>: hardware runs the whole stream itself: <b>6.89 µs per block, 10.5× faster</b>. 850 clock cycles at 125 MHz."])
H2("5.6 STEP 5: the independent check")
CODE("board weights vs model: PASS (bit-exact)\n"
     "board checks: per_block PASS, stream PASS, python PASS\n"
     "board time per block: ARM 72.25 us, ... stream 6.89 us -> speed-up vs the ARM 10.49x")
story.append(P("The plot script on the PC reads <font face='Mono'>board.txt</font> and compares the board's final weights "
               "with the Python model once more. <b>PASS (bit-exact)</b> = the demo worked."))

# ================================================================ 6
H1("6. The three figures")
H2("6.1 Beam patterns (fig_patterns.png)")
IMG(A("sceneA", "fig_patterns.png"), 160, "Scene A, measured with the board's weights.")
B(["Each colour is one beam; the x-axis is the direction (angle), the y-axis how strongly the beam hears that direction.",
   "Each beam has its <b>peak (0 dB) on its own user</b> (dashed line of the same colour).",
   "At the other users and at the <b>jammer (black line, +25°)</b> the curves dive down to −50 dB and below: these are the <b>nulls</b>."])
SAY("\"Every colour is one beam. Look: the blue beam listens to user 0 at −45 degrees and is deaf in the "
    "directions of the other three users and of the jammer.\"")
H2("6.2 Before and after (fig_outputs.png)")
IMG(A("sceneA", "fig_outputs.png"), 174, "Scene A, last 20 blocks, board weights.")
B(["<b>Left (antenna 0, input)</b>: what one antenna receives: a shapeless cloud. You cannot see any user's data.",
   "<b>Right (beam outputs)</b>: each beam gives <b>4 tight dots</b> = the 4 QPSK symbols of its user; '+' marks the "
   "true values. The users are separated and their data can be read."])
SAY("\"Left is one antenna: noise and mixed signals. After our beamformer, every user comes out as four clean dots: "
    "that is the data they sent.\"")
H2("6.3 Learning curve (fig_learning.png)")
IMG(A("sceneA", "fig_learning.png"), 150, "Scene A: error of each beam over the 150 blocks.")
B(["The error falls by about <b>28 dB in about 70 blocks</b>, then stays at the noise floor.",
   "Lines = bit-exact model, dotted = floating point, dashed = Wiener (best possible). "
   "<b>The board's dots sit exactly on the model lines.</b>"])
H2("6.4 Scene B: 8 users, all 64 PEs")
IMG(A("sceneB", "fig_patterns.png"), 160, "Scene B: 8 beams learned at the same time, one per PE column.")
story.append(P("8 users, 8 beams: every beam peaks on its own user and has nulls on the other seven. "
               "All 8 reach <b>+28.3 to +28.8 dB</b>. The hardware time is still 6.89 µs per block, but the ARM now needs "
               "140.8 µs, so the speed-up is <b>20.4×</b>."))
IMG(A("sceneB", "fig_outputs.png"), 174, "Scene B: 8 clean QPSK outputs from one mixed antenna signal.")

# ================================================================ 7
H1("7. What we achieved")
H2("7.1 Demo scenes on the board (26 Nov 2026)")
TBL([["Scene", "Sources", "SINR before → after", "ARM", "Our hardware", "Speed-up", "Bit-exact"],
     ["A", "4 users + 1 jammer", "−11.1 → +28.4 … 28.7 dB", "72.2 µs", "6.89 µs", "<b>10.5×</b>", "PASS"],
     ["B", "8 users", "−8.5 → +28.3 … 28.8 dB", "140.8 µs", "6.89 µs", "<b>20.4×</b>", "PASS"],
     ["C", "4 users + 2 strong jammers, SNR 15 dB", "−18.2 → +17.2 … 18.2 dB", "72.2 µs", "6.89 µs", "<b>10.5×</b>", "PASS"]],
    [13, 42, 40, 18, 22, 18, 21])
H2("7.2 Speed for every case we tested")
TBL([["Beams", "Samples per block", "ARM", "Hardware (stream)", "Speed-up", "PL cycles"],
     ["1", "32", "19.9 µs", "6.89 µs", "2.9×", "850"],
     ["4", "8", "22.4 µs", "4.57 µs", "4.9×", "562"],
     ["4", "16", "37.8 µs", "5.34 µs", "7.1×", "658"],
     ["4", "24", "59.0 µs", "6.12 µs", "9.6×", "754"],
     ["4", "32", "72.2 µs", "6.89 µs", "10.5×", "850"],
     ["8", "32", "140.8 µs", "6.89 µs", "<b>20.4×</b>", "850"]], [16, 30, 26, 36, 28, 38])
story.append(P("<b>The key point:</b> the hardware takes the <b>same 850 cycles for 1, 4 or 8 beams</b>, because each beam uses "
               "one PE column and the columns work in parallel. The ARM has to do each beam one after the other, so its time "
               "grows. More beams = bigger win.", "key"))
H2("7.3 What this proves about our design")
B(["<b>Correct:</b> 150 blocks × every scene, the hardware equals the ARM and Python to the last bit.",
   "<b>Fast:</b> 10.5× (4 beams) to 20.4× (8 beams) faster than the ARM.",
   "<b>Autonomous:</b> one start command runs all 150 blocks; DMA and ARM work are hidden behind the computation "
   "(only about 0.09 µs per block of overhead).",
   "<b>General:</b> the same bitstream runs matrix multiply (34.8×), Block-LMS (1.9×) and beamforming (20.4×)."])

# ================================================================ 8
H1("8. Questions you may get, and troubleshooting")
H2("Questions")
TBL([["Question", "Answer"],
     ["Why is 8 beams 20× but 1 beam only 2.9×?", "The hardware time (850 cycles) is the same for 1–8 beams; only the ARM slows down with more beams."],
     ["What does bit-exact mean?", "Every number is identical to the reference, not just close. The hardware does exactly the same integer maths."],
     ["Is the data real?", "It is simulated with a realistic model (array phases, QPSK users, jammer, noise). Real recordings can be loaded with -FromFile."],
     ["What if there are more sources than antennas?", "8 antennas can null at most 7 sources. With 8 users + 1 jammer some beams get worse: physics, not the hardware (still bit-exact)."],
     ["Is the ARM comparison fair?", "The ARM runs plain C with -O2, without its NEON vector unit. NEON would make the ARM faster; our hardware times stay the same."],
     ["Why not faster than 125 MHz?", "We tested 130 MHz (misses timing by 0.085 ns) and 142.9 MHz (misses by 0.83 ns). 125 MHz is the tested, safe clock."]], [58, 116])
H2("If something goes wrong")
TBL([["You see", "Do this"],
     ["Notepad opens", "you typed .\\run_demo.ps1 in Command Prompt: use <font face='Mono'>.\\run_demo.bat</font>"],
     ["'run_demo' is not recognized", "add <font face='Mono'>.\\</font> in front: <font face='Mono'>.\\run_demo.bat</font>"],
     ["No complete output from the board", "check USB, power, JP5 on JTAG, the COM port (<font face='Mono'>-Port COMxx</font>); press PS-SRST and run again"],
     ["Access to the port COM26 is denied", "close any serial terminal that uses the port"],
     ["xsct: no targets found", "unplug and replug the USB cable, wait 5 s, run again"],
     ["python not found / module missing", "install Python 3; <font face='Mono'>python -m pip install numpy matplotlib</font>"],
     ["Board does not work at all", "<font face='Mono'>.\\run_demo.bat -SkipBoard</font> shows the model plots; show the saved results in <font face='Mono'>demo\\out\\</font> or <font face='Mono'>sw\\bf\\results\\</font>"]], [56, 118])

doc = Doc(PDF, title="Beamforming demo guide", author="SIMD-Processor group", subject="Zybo beamforming demo: steps, data, output, results")
doc.multiBuild(story)
print("written", PDF)
