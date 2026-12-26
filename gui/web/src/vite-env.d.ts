/// <reference types="vite/client" />

/** the Tempo vendordep descriptors this build carries; see vendordepsPlugin.ts. */
declare module "virtual:tempo-vendordeps" {
  const vendordeps: {
    version: string;
    pythonVersion: string;
    wpilib2026Version: string;
    defaultBundle: string;
    bundles: { id: string; wpilibVersion: string; fileName: string }[];
    descriptors: Record<string, string>;
  };
  export default vendordeps;
}
