// Adapted from shadcn/ui's Sidebar composition for an always-visible floating panel.
// https://ui.shadcn.com/docs/components/radix/sidebar
import type { ComponentProps } from "react";
import { Slot } from "@radix-ui/react-slot";
import { cn } from "./lib/classes";
import "./lib/glass.css";
import "./lib/sidebar.css";

export function Sidebar({ className, ...props }: ComponentProps<"aside">) {
  return <aside data-slot="sidebar" data-sidebar="sidebar" data-variant="floating" className={cn("glass-surface glass-sidebar", className)} {...props} />;
}

export function SidebarHeader({ className, ...props }: ComponentProps<"div">) {
  return <div data-slot="sidebar-header" data-sidebar="header" className={cn("glass-sidebar-header", className)} {...props} />;
}

export function SidebarContent({ className, ...props }: ComponentProps<"div">) {
  return <div data-slot="sidebar-content" data-sidebar="content" className={cn("glass-sidebar-content", className)} {...props} />;
}

export function SidebarFooter({ className, ...props }: ComponentProps<"div">) {
  return <div data-slot="sidebar-footer" data-sidebar="footer" className={cn("glass-sidebar-footer", className)} {...props} />;
}

export function SidebarMenu({ className, ...props }: ComponentProps<"ul">) {
  return <ul data-slot="sidebar-menu" data-sidebar="menu" className={cn("glass-sidebar-menu", className)} {...props} />;
}

export function SidebarMenuItem({ className, ...props }: ComponentProps<"li">) {
  return <li data-slot="sidebar-menu-item" data-sidebar="menu-item" className={cn("glass-sidebar-menu-item", className)} {...props} />;
}

export function SidebarMenuButton({
  asChild = false, isActive = false, className, ...props
}: ComponentProps<"button"> & { asChild?: boolean; isActive?: boolean }) {
  const Component = asChild ? Slot : "button";
  return <Component
    {...(!asChild && { type: "button" })}
    data-slot="sidebar-menu-button"
    data-sidebar="menu-button"
    data-active={isActive}
    aria-current={isActive ? "page" : undefined}
    className={cn("glass-sidebar-menu-button", className)}
    {...props}
  />;
}
