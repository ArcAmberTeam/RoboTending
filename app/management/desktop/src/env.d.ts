import type { ManagerAPI } from "./packages/contracts";

declare global {
  interface Window { manager?: ManagerAPI; }
}
