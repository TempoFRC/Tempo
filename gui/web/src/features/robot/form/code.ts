// generated code uses custom panes instead of scalar bindings.

import { buildRegistry } from "../../../components/form/registry";
import { registerDefaultSchema } from "../../../components/form/layoutStore";
import type { PageSchema } from "../../../components/form/Schema";

export const CODE_PAGE = "robot.code";

/** no values to bind; the panes below are custom items. */
export const emptyRegistry = buildRegistry<unknown>([]);

export const CODE_DEFAULT: PageSchema = {
  version: 1,
  page: CODE_PAGE,
  columns: 12,
  sections: [
    {
      id: "code", title: "Generated configuration", collapsed: false,
      items: [
        { kind: "custom", id: "k-lang", key: "language", span: 12, visible: true },
        { kind: "custom", id: "k-bumper", key: "bumperCode", span: 12, visible: true },
        { kind: "custom", id: "k-robot", key: "robotCode", span: 12, visible: true },
      ],
    },
  ],
};

registerDefaultSchema(CODE_DEFAULT);
