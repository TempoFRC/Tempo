import { describe, it, expect, beforeEach } from "vitest";
import { render, screen } from "@testing-library/react";
import { RobotConfig } from "./RobotConfig";

describe("Robot configuration scope", () => {
  beforeEach(() => sessionStorage.clear());
  it("keeps drivetrain setup separate from the command library", () => {
    render(<RobotConfig />);
    expect(screen.queryByText("Commands")).toBeNull();
    expect(screen.queryByRole("button", { name: "Code" })).toBeNull();
    expect(screen.queryByLabelText("Command label")).toBeNull();
  });
});
