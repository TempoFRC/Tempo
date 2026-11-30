// the named-command manager is a custom pane with variable-length rows.

import { buildRegistry } from "../../components/form/registry";
import { registerDefaultSchema } from "../../components/form/layoutStore";
import type { PageSchema } from "../../components/form/Schema";

export const MANAGER_PAGE = "app.manager";

/** no values to bind; the list below is a custom item. */
export const managerRegistry = buildRegistry<unknown>([]);

export const MANAGER_DEFAULT: PageSchema = {
  version: 1,
  page: MANAGER_PAGE,
  columns: 12,
  sections: [
    {
      id: "manage", title: "Project-wide names", collapsed: false,
      items: [
        { kind: "custom", id: "m-commands", key: "commands", span: 12, visible: true },
      ],
    },
  ],
};

registerDefaultSchema(MANAGER_DEFAULT);
