// every UI icon, one standalone SVG file each. Files follow the rules in
// icons.test.ts; the Icon component renders them inline so they take the
// text color.
import arrowDown from "./arrow-down.svg?raw";
import arrowLeft from "./arrow-left.svg?raw";
import arrowUp from "./arrow-up.svg?raw";
import auto from "./auto.svg?raw";
import autos from "./autos.svg?raw";
import book from "./book.svg?raw";
import branch from "./branch.svg?raw";
import caretRight from "./caret-right.svg?raw";
import check from "./check.svg?raw";
import chevronDown from "./chevron-down.svg?raw";
import chevronLeft from "./chevron-left.svg?raw";
import chevronRight from "./chevron-right.svg?raw";
import close from "./close.svg?raw";
import code from "./code.svg?raw";
import command from "./command.svg?raw";
import connect from "./connect.svg?raw";
import crosshair from "./crosshair.svg?raw";
import deadline from "./deadline.svg?raw";
import dot from "./dot.svg?raw";
import dotOutline from "./dot-outline.svg?raw";
import drive from "./drive.svg?raw";
import duplicate from "./duplicate.svg?raw";
import editor from "./editor.svg?raw";
import eye from "./eye.svg?raw";
import eyeOff from "./eye-off.svg?raw";
import flag from "./flag.svg?raw";
import folder from "./folder.svg?raw";
import grip from "./grip.svg?raw";
import group from "./group.svg?raw";
import keyboard from "./keyboard.svg?raw";
import landmark from "./landmark.svg?raw";
import legend from "./legend.svg?raw";
import loop from "./loop.svg?raw";
import minus from "./minus.svg?raw";
import mirrorField from "./mirror-field.svg?raw";
import more from "./more.svg?raw";
import nextWaypoint from "./next-waypoint.svg?raw";
import open from "./open.svg?raw";
import packs from "./packs.svg?raw";
import parallel from "./parallel.svg?raw";
import pause from "./pause.svg?raw";
import play from "./play.svg?raw";
import plus from "./plus.svg?raw";
import point from "./point.svg?raw";
import previousWaypoint from "./previous-waypoint.svg?raw";
import race from "./race.svg?raw";
import redo from "./redo.svg?raw";
import reset from "./reset.svg?raw";
import robot from "./robot.svg?raw";
import savedWaypoint from "./saved-waypoint.svg?raw";
import sequence from "./sequence.svg?raw";
import settings from "./settings.svg?raw";
import then from "./then.svg?raw";
import trash from "./trash.svg?raw";
import undo from "./undo.svg?raw";
import wait from "./wait.svg?raw";
import warning from "./warning.svg?raw";
import search from "./search.svg?raw";
import home from "./home.svg?raw";
import grid from "./grid.svg?raw";
import select from "./select.svg?raw";
import waypointAdd from "./waypoint-add.svg?raw";
import avoid from "./avoid.svg?raw";
import keepIn from "./keep-in.svg?raw";
import speed from "./speed.svg?raw";
import crossing from "./crossing.svg?raw";
import rotation from "./rotation.svg?raw";
import lock from "./lock.svg?raw";
import extension from "./extension.svg?raw";
import field from "./field.svg?raw";
import library from "./library.svg?raw";
import layers from "./layers.svg?raw";
import image from "./image.svg?raw";
import zoomIn from "./zoom-in.svg?raw";
import zoomOut from "./zoom-out.svg?raw";
import fit from "./fit.svg?raw";
import pan from "./pan.svg?raw";
import fullscreen from "./fullscreen.svg?raw";
import skipBack from "./skip-back.svg?raw";
import error from "./error.svg?raw";
import info from "./info.svg?raw";
import pencil from "./pencil.svg?raw";
import importIcon from "./import.svg?raw";
import checkStep from "./check-step.svg?raw";

/** a file's markup without its comments or the whitespace between tags, which would render as text. */
export const inlineIcon = (svg: string) => svg.replace(/<!--[\s\S]*?-->/g, "").replace(/>\s+</g, "><").trim();

export const ICONS = {
  "search": inlineIcon(search),
  "home": inlineIcon(home),
  "grid": inlineIcon(grid),
  "arrow-down": inlineIcon(arrowDown),
  "arrow-left": inlineIcon(arrowLeft),
  "arrow-up": inlineIcon(arrowUp),
  "auto": inlineIcon(auto),
  "autos": inlineIcon(autos),
  "book": inlineIcon(book),
  "branch": inlineIcon(branch),
  "caret-right": inlineIcon(caretRight),
  "check": inlineIcon(check),
  "chevron-down": inlineIcon(chevronDown),
  "chevron-left": inlineIcon(chevronLeft),
  "chevron-right": inlineIcon(chevronRight),
  "close": inlineIcon(close),
  "code": inlineIcon(code),
  "command": inlineIcon(command),
  "connect": inlineIcon(connect),
  "crosshair": inlineIcon(crosshair),
  "deadline": inlineIcon(deadline),
  "dot": inlineIcon(dot),
  "dot-outline": inlineIcon(dotOutline),
  "drive": inlineIcon(drive),
  "duplicate": inlineIcon(duplicate),
  "editor": inlineIcon(editor),
  "eye": inlineIcon(eye),
  "eye-off": inlineIcon(eyeOff),
  "flag": inlineIcon(flag),
  "folder": inlineIcon(folder),
  "grip": inlineIcon(grip),
  "group": inlineIcon(group),
  "keyboard": inlineIcon(keyboard),
  "landmark": inlineIcon(landmark),
  "legend": inlineIcon(legend),
  "loop": inlineIcon(loop),
  "minus": inlineIcon(minus),
  "mirror-field": inlineIcon(mirrorField),
  "more": inlineIcon(more),
  "next-waypoint": inlineIcon(nextWaypoint),
  "open": inlineIcon(open),
  "packs": inlineIcon(packs),
  "parallel": inlineIcon(parallel),
  "pause": inlineIcon(pause),
  "play": inlineIcon(play),
  "plus": inlineIcon(plus),
  "point": inlineIcon(point),
  "previous-waypoint": inlineIcon(previousWaypoint),
  "race": inlineIcon(race),
  "redo": inlineIcon(redo),
  "reset": inlineIcon(reset),
  "robot": inlineIcon(robot),
  "saved-waypoint": inlineIcon(savedWaypoint),
  "sequence": inlineIcon(sequence),
  "settings": inlineIcon(settings),
  "then": inlineIcon(then),
  "trash": inlineIcon(trash),
  "undo": inlineIcon(undo),
  "wait": inlineIcon(wait),
  "warning": inlineIcon(warning),
  "select": inlineIcon(select),
  "waypoint-add": inlineIcon(waypointAdd),
  "avoid": inlineIcon(avoid),
  "keep-in": inlineIcon(keepIn),
  "speed": inlineIcon(speed),
  "crossing": inlineIcon(crossing),
  "rotation": inlineIcon(rotation),
  "lock": inlineIcon(lock),
  "extension": inlineIcon(extension),
  "field": inlineIcon(field),
  "library": inlineIcon(library),
  "layers": inlineIcon(layers),
  "image": inlineIcon(image),
  "zoom-in": inlineIcon(zoomIn),
  "zoom-out": inlineIcon(zoomOut),
  "fit": inlineIcon(fit),
  "pan": inlineIcon(pan),
  "fullscreen": inlineIcon(fullscreen),
  "skip-back": inlineIcon(skipBack),
  "error": inlineIcon(error),
  "info": inlineIcon(info),
  "pencil": inlineIcon(pencil),
  "import": inlineIcon(importIcon),
  "check-step": inlineIcon(checkStep),
} as const;

export type IconName = keyof typeof ICONS;
