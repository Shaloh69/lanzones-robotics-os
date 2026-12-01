// Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
//
// TALON Help reference (spec 4.1): plain-language explanation + a concrete
// worked example per entry. Branding is the permanent first entry (spec 8).
#include <LzOS.h>
#include <LzUi.h>

#include "build_id.h"

static const LzHelpEntry HELP[] = {
    // branding line as the permanent top row of the index (spec 8)
    {"LANZONES x KOOGS",
     "TALON Sumobot OS\n" LZ_FW_VERSION "\n"
     "Owned by\n Team Lanzones\nPartnered by\n Koogs Robotics\n"
     "Build ID:\n " TALON_BUILD_ID},
    {"Remote Controls",
     "^ v  move/change\n     (hold = fast)\nOK   open / save\n"
     "     hold = confirm\n<    back / cancel\n>    test (where\n"
     "     offered)\n#    START / STOP\n*    STOP all\n1-9  pick strategy\n"
     "0    DRIVE mode\nIn DRIVE: arrows\ndrive, 1-4 speed,\nOK exits."},
    {"Main Menu",
     "RUN: pick + start\nDRIVE: remote RC\nSTRATEGIES: edit\n plays\n"
     "SENSORS: live\n radar\nSETTINGS: speed,\n sensors, motors,\n"
     "timing, remote\nTOOLS: calibrate,\n motor test, IMU,\n battery"},
    {"Blackbox",
     "Records every match\n+ DRIVE/Track run:\n20x a second what\nall sensors see,\n"
     "phase, motor cmd\nand real output,\nplus every event\n(escape, phase\n"
     "change + why, key\npresses) and all\nsettings. Last 10\nkept. TOOLS>\n"
     "Blackbox = summary;\nfull CSV: plug USB\n+ blackbox_pull.py"},
    {"Edge Escape Setup",
     "SETTINGS>Timing.\nReverse time x\nreverse speed = how\nfar it backs up (~cm\n"
     "shown). Then it\nturns a random 90-\n200 deg away from\nthe edge. Angles\nuse Turn90: press >\n"
     "= one FULL spin;\nraise the ms if it\nstops short, lower\nif it goes past\nwhere it started."},
    {"Push PWM Freq",
     "During a head-on\npush the motor PWM\ndrops to a low\nfrequency (SETTINGS>\n"
     "Motors>Push PWM).\nLow = pulsey, more\nbreakaway; high =\nsmooth. At a dead\n"
     "stall the torque is\nthe same either way,\nso compare matches\nin the blackbox.\n"
     "OFF if >= PWM freq."},
    {"Blind Test Run",
     "RUN screen: press\n> to toggle BLIND,\nthen OK arms, OK\nagain runs. Enemy\n"
     "sensors are ignored\nso it only searches\nand does edge\nescape - test\n"
     "patterns safely.\nLeaving RUN turns\nit off again."},
    {"Arm and Go",
     "RUN screen: OK =\nARM. The RED LED\ncomes on and the\nmotors stay off.\n"
     "OK again = GO.\n< or * cancels.\nChanging strategy\nor leaving RUN\ndisarms. # does\n"
     "the same from any\nscreen."},
    {"Track Test",
     "SENSORS then > (or\nTOOLS>Track test):\nthe bot STAYS PUT\nand only turns to\n"
     "face your hand.\nCenter sees it =\nholds still. Checks\nevery sensor and\n"
     "the turn direction\nbefore a match.\nTurn speed sets how\nfast. < stops."},
    {"Reading the Radar",
     "5 bars = sensors\nSL L C R SR.\nTaller = closer.\nSolid = inside\n"
     "Detect range (it\nwill attack).\nHollow = seen but\ntoo far. X = "
     "sensor\nfailed, - = off.\nDotted line =\ndetect range.\nEDGE "
     "boxes fill\non the white line."},
    {"PID Tuning",
     "Kp reacts to the\ncurrent error, Ki\ncorrects long-term\ndrift, Kd "
     "smooths\nsudden changes.\nExample: if your\nbot overshoots the\n"
     "opponent and\nwobbles, lower Kp\nfrom 2.0 to 1.5 or\nraise Kd from "
     "0.1\nto 0.3."},
    {"Strategy & Phases",
     "A Strategy is a\nnamed playbook\nmade of Phases.\nExample strategy\n"
     "vs_HeavyBot:\nPhase 1 = Sweep\n(search) for 2s\nPhase 2 = Curve\n"
     "Attack until\nopponent detected\nPhase 3 = Straight\nRam until edge\n"
     "detected."},
    {"Preset Library",
     "STRATEGIES > Preset\nlibrary: 18 ready\nfights. OK copies\none into a slot\n"
     "(1-9 = remote keys)\nthen edit it like\nany strategy.\nSlots 1-9 ship as:\n"
     "Classic Tornado\nSentry SideStepR\nSideStepL Woodpeck\nFlanker BackAway\n"
     "Blitz. Reset puts\nthem back."},
    {"Loop Back To",
     "After the last\nphase it jumps to\nthis phase, so an\nopening (dodge,\n"
     "back-away, 180)\nruns ONCE. Example\nSideStepR: P1 turn\nP2 dash P3 turn\n"
     "P4 sweep P5 curve,\nloop back to P4."},
    {"Lost Opponent",
     "Trigger 'Lost opp':\nends a phase once\nno sensor has seen\nthe opponent for\n"
     "0.3s. Use it on\nattacks: ram until\nlost, then the loop\ngoes back to\n"
     "searching instead\nof driving blind."},
    {"Transition Trigger",
     "Each phase ends\none of four ways:\nafter a fixed\nTime, once the\n"
     "opponent is\nDetected, once an\nEdge is seen, or\non Contact (the\n"
     "bumper switch).\nExample: a Sweep\nphase set to\nUntil-opponent\n"
     "keeps spinning in\nplace until a\nsensor sees\nsomething in "
     "range."},
    {"Give-Up Timer",
     "If your strategy\nis not gaining\nground, this\nsafety timer\nforces "
     "a Retreat\ninstead of\nstalling into a\nloss. Example: set\nto 4.0s - "
     "if 4s\npass in an ATTACK\nphase with no\ndistance decrease\nor push "
     "impact,\nthe bot switches\nto your chosen\nRetreat."},
    {"Sensor Health",
     "Shows live reads\nfor all 8 sensors\n(5 distance + 2\nedge + 1 bump).\n"
     "PASS / a distance\nmeans it answered;\nFAIL means it timed\nout or reads "
     "0V\n(unplugged) - check\nwiring before\nyour match. Analog\nboards also "
     "show\nmillivolts. OFF =\ndisabled in\nCONFIG>Sensors."},
    {"Calibration",
     "Edge Verification\nCheck: place the\nbot on the white\nboundary, "
     "confirm\nboth sensors TRIP;\nthen on dark clay,\nconfirm both "
     "CLEAR.\nIf backwards, flip\nEdge Polarity\n(Active-High/Low).\nThe "
     "actual\nthreshold lives on\nthe module's trim\npot. Distance\n"
     "Zero: Center sensor\nat a flat target\n(100mm ToF, 200mm\nanalog), SELECT\n"
     "stores the offset."},
    {"Orientation (IMU)",
     "Detects tilt or\nflip. Example:\nwith Auto-Stop on\nFlip enabled, if\n"
     "the bot gets\nflipped in a match\nthe motors cut\nimmediately "
     "instead\nof spinning\nuselessly."},
    {"Motor Test",
     "Jog each motor\nbefore a match to\nconfirm wiring\ndirection.\n"
     "Example: if Left\nForward spins the\nwheel backward,\nswap that "
     "motor's\ntwo leads."},
    {"Profiles",
     "Save named\nsnapshots of your\nfull config.\nExample: save\n"
     "vs_HeavyBot\n(aggressive, high\ngive-up timeout)\nand vs_FastBot\n"
     "(Curve Attack\nfocus, short\ntimeout), then\nLoad whichever\nfits "
     "your next\nopponent."},
    {"Lock Config",
     "Locks all\nConfigure screens\nso a stray press\ncannot change "
     "your\nsettings between\nmatches. Example:\nenable right after\nyour "
     "final practice\nrun, before\nwalking to the\ndohyo. Survives\npower "
     "cycles."},
    {"Traction Control",
     "Detects wheels\nspinning without\nmoving the robot -\nusually a hard\n"
     "push against a\nheavier opponent.\nExample: Response\n= Reduce Power:\n"
     "on slip mid-attack\nthe bot briefly\neases throttle to\nregain grip\n"
     "instead of\ngrinding wheels."},
    {"Ramp-Up/Ramp-Down",
     "Instead of\nsnapping to full\nspeed on attack\n(which spins the\n"
     "wheels on launch),\nRamp-Up builds\nspeed gradually.\nExample: 300ms\n"
     "Ramp-Up on a\nStraight Ram for a\ncleaner, more\ncontrolled charge."},
    {"Search Radius",
     "How tight or wide\nyour search arcs.\nExample: Radius 0\nspins in "
     "place\n(cramped dohyo\ncenter); higher\nradius sweeps a\nwider arc "
     "(better\nfor open ring\nspace). Spin=0 and\nSweep=wide are\npresets "
     "on the\nsame dial."},
    {"Crawl",
     "A slow, cautious\nforward creep -\ndistinct from a\nfull charge.\n"
     "Example: Crawl\nnear a suspected\nboundary to probe\ncarefully, or "
     "to\nbait an opponent\ninto revealing its\nposition before\n"
     "committing."},
    {"Angled Turn",
     "Turns to a precise\nangle instead of a\nfull spin or fixed\n90. "
     "Example: 45\ndeg Clockwise sets\na specific attack\nangle against a\n"
     "partially-detected\nopponent without\novershooting."},
    {"Sensor Ignore Win",
     "After a sharp turn\nsensors can give\nfalse readings\nwhile the "
     "chassis\nrotates. Pick\nwhich sensors are\nmuted for a short\nwindow "
     "at phase\nstart. Example:\nCenter only,\n200ms, on an "
     "Angled\nTurn - Center\nis ignored during\nthe turn, Left/\nRight "
     "sensors stay live."},
    {"Edge Escape",
     "Whole-strategy\nsafety: any edge\ntrip interrupts\nthe current "
     "phase\nand runs your\nescape maneuver,\nthen your resume\nchoice. "
     "Example:\nBackup+Turn then\nFall Back to\nSearch. Only a\nphase's "
     "ignore\nwindow with Edge\nsensors listed can\nsuppress it, and\nonly "
     "for that\nwindow."},
    {"Match Timer/Boost",
     "Many rulesets give\nthe win to the\nmost aggressive\nbot if time "
     "runs\nout. Example:\nboost threshold =\nlast 20s - with no\nclear "
     "win by then\nthe bot jumps to\nyour Boost Target\nPhase (e.g. a "
     "max\ncommitment Ram)\ninstead of waiting\nout the clock."},
    {"Quick Rematch",
     "A round often has\nmultiple bouts.\nAfter MATCH OVER,\npress START "
     "on the\nRun screen to\nreset state and\nre-arm the\ncountdown - "
     "no\nmenu backtracking\nbetween bouts."},
    {"Bump Sensor",
     "The front bumper\nmicroswitch\nconfirms actual\nphysical contact,\n"
     "not just nearby\nproximity like the\ndistance sensors. If it\nreads "
     "backwards,\nflip Bump Polarity\nin CALIBRATE.\nExample: set a Ram\n"
     "phase's trigger to\nContact instead of\nOpponent so it\ncommits "
     "until it\ntruly connects."},
    {"Strategy Switch",
     "A physical DIP or\nrotary switch lets\nyou pick a saved\nstrategy by "
     "flipping\na switch instead\nof the OLED menu -\nhandy for quick\n"
     "swaps between\nbouts. It only\ntakes effect while\nidle or after a\n"
     "match - never\nmid-fight. Lock\nConfig blocks it\ntoo - it changes "
     "what\nfights, exactly what\nLock Config exists\nto freeze."},
    {"Config Exp/Import",
     "Copies a tuned\nsetup to another\nboard over the USB\nserial port "
     "(115200)\ninstead of\nre-tuning. Same\nboard type only. Example:\nexport vs_HeavyBot\nfrom "
     "your main bot\nand import it on\nthe backup unit\nfrom the "
     "Profiles\nmenu."},
    {"Motor Output",
     "CONFIG>Motor Config\nDriver: Dual-PWM\nfor BTS7960, PWM+\nDIR for most "
     "small\ndrivers. PWM freq:\nhigher = quieter;\nlower = more torque\n"
     "at low speed on\nsome drivers.\nMin duty: raise\nuntil START (test)\n"
     "just turns the\nwheels. Trim: bot\ndrifts left? add\n+% (slows right).\n"
     "Invert flips a\nside's direction."},
    {"Speeds",
     "Search speed runs\nSpin/Sweep, Turn\nspeed runs Angled\nTurns and "
     "escape\nturns. Accel limit\ncaps how fast the\nmotors speed up\n"
     "(%/s, 0=off) to\nstop wheelspin;\nslowing and edge\nescapes are "
     "never\nlimited. Example:\n800%/s = 0->80%\nin 0.1s."},
    {"Motion Timing",
     "Turn 90 time: how\nlong a pivot at\nTurn speed takes\nto turn 90 deg.\n"
     "Press START in the\neditor - adjust\nuntil it turns\nexactly 90. "
     "Angled\nTurns scale from\nit. Backup/Escape\nturn set the edge\n"
     "escape and give-up\nmoves. Countdown\nis the arm delay\n(most rules: 5s)."},
    {"Sensors & Range",
     "Detect range: only\nthings closer than\nthis count as the\nopponent "
     "(ignores\nthe crowd past the\nring). Example:\nmega ring 154cm ->\n"
     "1000mm. Sensors\nin use: turn off a\nbroken one. Models\n(analog): pick "
     "the\nSharp part so mm\nare right. Filter\nsmooths spikes.\nEdge confirm "
     "needs\nwhite N ms (glare)."},
    {"IR Remote",
     "Board buttons set\nup; the remote\nruns the robot.\n1-9: pick "
     "strategy\nOK: START / STOP\n*: STOP everything\nArrows: drive "
     "(RC)\nwhile held - let\ngo and it stops.\n#: manual speed\n"
     "25/50/75/100%.\nPowers up in\nconfig mode, never\narmed. "
     "Check keys\nin CONFIG>Remote>\nRemote test."},
    {"Edge Left/Right",
     "SETTINGS>Sensors:\neach edge sensor\nis Normal,\nInverted (reads\n"
     "backwards - flips\njust that side) or\nOFF (not fitted:\nignored). OFF "
     "means\nthat side can't see\nthe ring edge!"},
    {"Arm Edge Check",
     "RUN MODE refuses\nto arm while an\nedge sensor reads\nwhite - the "
     "bot\nstarts on black,\nso that means\nwrong polarity or\na cut wire. "
     "Turn\nit OFF in SETTINGS>\nSensors only for\nbench tests on a\nwhite table.\n"
     "No edge sensors\nwired yet? Set\nSETTINGS>Sensors>\nEdge sensors OFF -\n"
     "then it can't see\nthe ring edge!"},
};

static LzHelpIndexScreen helpIndex(HELP, sizeof(HELP) / sizeof(HELP[0]));
void openHelpScreen() { OS.push(&helpIndex); }
