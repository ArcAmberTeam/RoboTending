import type { ComponentProps } from "react";
import { cn } from "./lib/classes";
import "./lib/switch.css";

type SwitchProps = Omit<ComponentProps<"button">, "onClick" | "role" | "aria-checked"> & {
  checked: boolean;
  onCheckedChange: (checked: boolean) => void;
};

export function Switch({ checked, onCheckedChange, className, ...props }: SwitchProps) {
  return <button {...props} type="button" role="switch" aria-checked={checked}
    data-slot="switch" data-state={checked ? "checked" : "unchecked"}
    className={cn("power-switch", className)} onClick={() => onCheckedChange(!checked)}>
    <span className="power-switch-thumb" aria-hidden="true" />
  </button>;
}
