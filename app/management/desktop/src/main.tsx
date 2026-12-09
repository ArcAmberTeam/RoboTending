import { StrictMode } from "react";
import { createRoot } from "react-dom/client";
import { Management } from "./packages/management";
import { browserAPI } from "./packages/transport/browser";
import "@fontsource-variable/inter";
import "./packages/ui/typography.css";
import "./style.css";

createRoot(document.getElementById("root")!).render(
  <StrictMode><Management api={window.manager ?? browserAPI} /></StrictMode>,
);
