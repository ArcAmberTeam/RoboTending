import type { ComponentProps } from "react";
import { cn } from "./lib/classes";
import "./lib/glass.css";

export function Card({ className, ...props }: ComponentProps<"div">) {
  return <div data-slot="card" className={cn("glass-surface", className)} {...props} />;
}
