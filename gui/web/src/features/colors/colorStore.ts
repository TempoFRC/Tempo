// the chosen colours: a preset or a saved custom theme, and the custom
// themes. Saved on their own, versioned, beside settings.
import { create } from "zustand";
import { COLOR_NAMES, DEFAULT_COLORS, PRESET_BY_ID, type PresetId, type ThemeColors } from "./palette";
import { DEFAULT_THEME, resolveTheme, type Theme } from "./theme";
import { hexColorOf } from "./vision";
import { applyThemeCss } from "./css";
import { loadPersisted, save } from "../../workspace/persist";

export const COLORS_KEY = "tempo.colors.v1";
export const COLORS_FILE = "tempo-colors-v1.json";
export const COLORS_VERSION = 1;

export interface CustomTheme {
  id: string;
  name: string;
  /** the preset it was made from; its colour vision is the one the editor warns for. */
  base: PresetId;
  colors: ThemeColors;
}

export interface StoredColors { version: 1; active: string; customs: CustomTheme[] }

interface ColorState {
  /** a preset id or a custom theme's id. */
  active: string;
  customs: CustomTheme[];
  theme: Theme;
  hydrated: boolean;
  /** the saved colours came from a newer format; changes apply here and leave that file as it is. */
  newerFile: boolean;
  choose: (id: string) => void;
  /** saves a custom theme, new or edited, and makes it the active one. */
  saveCustom: (theme: CustomTheme) => void;
  removeCustom: (id: string) => void;
  hydrate: () => Promise<void>;
}

/** a theme's colours with every missing or unreadable one taken from `fallback`. */
export function completeColors(value: unknown, fallback: ThemeColors = DEFAULT_COLORS): ThemeColors {
  const source = value && typeof value === "object" ? value as Record<string, unknown> : {};
  return Object.fromEntries(COLOR_NAMES.map((name) => [name, hexColorOf(source[name]) ?? fallback[name]])) as ThemeColors;
}

/** a custom theme read from saved or imported data, or null when it is not one. */
export function readCustom(value: unknown): CustomTheme | null {
  const source = value as Partial<CustomTheme> | null;
  if (!source || typeof source !== "object" || typeof source.id !== "string" || !source.id || typeof source.name !== "string") return null;
  const base: PresetId = typeof source.base === "string" && PRESET_BY_ID.has(source.base) ? source.base as PresetId : "default";
  return { id: source.id, name: source.name.trim().slice(0, 60) || "Custom", base, colors: completeColors(source.colors, PRESET_BY_ID.get(base)!.colors) };
}

export function readStored(value: unknown): { active: string; customs: CustomTheme[] } {
  const stored = value as Partial<StoredColors> | null;
  if (!stored || typeof stored !== "object" || stored.version !== COLORS_VERSION) return { active: "default", customs: [] };
  const customs = Array.isArray(stored.customs) ? stored.customs.map(readCustom).filter((theme): theme is CustomTheme => theme !== null) : [];
  const unique = customs.filter((theme, index) => customs.findIndex((other) => other.id === theme.id) === index);
  const active = typeof stored.active === "string" && (PRESET_BY_ID.has(stored.active) || unique.some((theme) => theme.id === stored.active))
    ? stored.active : "default";
  return { active, customs: unique };
}

/** the colours `id` names among the presets and `customs`, or the default's. */
export function colorsOf(id: string, customs: readonly CustomTheme[]): ThemeColors {
  return PRESET_BY_ID.get(id)?.colors ?? customs.find((theme) => theme.id === id)?.colors ?? DEFAULT_COLORS;
}

export const useColorStore = create<ColorState>((set, get) => {
  const commit = (active: string, customs: CustomTheme[]) => {
    const colors = colorsOf(active, customs);
    const theme = colors === get().theme.colors ? get().theme : resolveTheme(colors);
    set({ active, customs, theme });
    applyThemeCss(theme);
    if (!get().newerFile) save(COLORS_KEY, COLORS_FILE, { version: COLORS_VERSION, active, customs } satisfies StoredColors);
  };
  return {
    active: "default",
    customs: [],
    theme: DEFAULT_THEME,
    hydrated: false,
    newerFile: false,
    choose: (id) => {
      if (!PRESET_BY_ID.has(id) && !get().customs.some((theme) => theme.id === id)) return;
      commit(id, get().customs);
    },
    saveCustom: (theme) => {
      const customs = get().customs.some((other) => other.id === theme.id)
        ? get().customs.map((other) => other.id === theme.id ? theme : other)
        : [...get().customs, theme];
      commit(theme.id, customs);
    },
    removeCustom: (id) => {
      const customs = get().customs.filter((theme) => theme.id !== id);
      commit(get().active === id ? "default" : get().active, customs);
    },
    hydrate: async () => {
      const stored = await loadPersisted<unknown>(COLORS_KEY, COLORS_FILE);
      const version = (stored as { version?: unknown } | null)?.version;
      const { active, customs } = readStored(stored);
      const theme = resolveTheme(colorsOf(active, customs));
      set({ active, customs, theme, hydrated: true, newerFile: typeof version === "number" && version > COLORS_VERSION });
      applyThemeCss(theme);
    },
  };
});

/** the active theme, for drawing code outside React. */
export function activeTheme(): Theme {
  return useColorStore.getState().theme;
}

/** the active theme, following changes. */
export function useTheme(): Theme {
  return useColorStore((state) => state.theme);
}
