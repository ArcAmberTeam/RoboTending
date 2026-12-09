// @ts-check

const PACKAGES_ROOT = "src/packages";
const R = PACKAGES_ROOT;
const PACKAGE_INTERNALS = `^${R}/[^/]+/[^/]+/`;

/** @type {import('dependency-cruiser').IConfiguration} */
module.exports = {
  forbidden: [
    {
      name: "renderer-no-server-runtime",
      severity: "error",
      from: { path: "^src/" },
      to: { path: "^(runtime/|[^/]+\\.config\\.ts$)" },
    },
    {
      name: "transport-only-contracts",
      severity: "error",
      from: { path: "^src/packages/transport/" },
      to: { path: "^src/", pathNot: "^src/packages/(transport|contracts)/" },
    },
    {
      name: "views-use-injected-api",
      severity: "error",
      from: { path: "^src/packages/(management|operator|ui)/" },
      to: { path: "^src/packages/transport/" },
    },
    {
      name: "renderer-no-node",
      severity: "error",
      from: { path: "^src/" },
      to: { dependencyTypes: ["core"] },
    },
    {
      name: "renderer-no-electron",
      severity: "error",
      from: { path: "^src/" },
      to: { path: "^(electron$|electron/|node_modules/electron/)" },
    },
    {
      name: "contracts-standalone",
      severity: "error",
      from: { path: "^src/packages/contracts/" },
      to: { pathNot: "^src/packages/contracts/" },
    },
    {
      name: "ui-no-management",
      severity: "error",
      from: { path: "^src/packages/ui/" },
      to: { path: "^src/packages/(management|operator|contracts)/" },
    },
    {
      name: "operator-no-management",
      severity: "error",
      from: { path: "^src/packages/operator/" },
      to: { path: "^src/packages/management/" },
    },
    {
      name: "server-runtime-only-contracts",
      severity: "error",
      from: { path: "^(electron/|runtime/)" },
      to: { path: "^src/", pathNot: "^src/packages/contracts/" },
    },
    {
      name: "entrypoint-boundary-from-app",
      comment:
        "App code may import package root entry points, but not package subfolders.",
      severity: "error",
      from: { pathNot: `^${R}/` },
      to: { path: PACKAGE_INTERNALS },
    },
    {
      name: "entrypoint-boundary-across-packages",
      comment:
        "Packages may reach other packages only through root entry points.",
      severity: "error",
      from: { path: `^${R}/([^/]+)/`, pathNot: `^${R}/[^/]+/tests/` },
      to: {
        path: PACKAGE_INTERNALS,
        pathNot: `^${R}/$1/`,
      },
    },
    {
      name: "tests-through-entrypoints",
      comment:
        "Tests may use entry points and their own test fixtures, but not implementation internals.",
      severity: "error",
      from: { path: `^${R}/([^/]+)/tests/` },
      to: {
        path: PACKAGE_INTERNALS,
        pathNot: `^${R}/$1/tests/`,
      },
    },
    {
      name: "tests-folder-is-private",
      comment: "Only tests may import files from a package tests folder.",
      severity: "error",
      from: { pathNot: `^${R}/[^/]+/tests/` },
      to: { path: `^${R}/[^/]+/tests/` },
    },
    {
      name: "no-circular",
      comment: "Dependency cycles are forbidden.",
      severity: "error",
      from: {},
      to: { circular: true },
    },
  ],
  options: {
    tsPreCompilationDeps: true,
    doNotFollow: { path: "node_modules" },
    tsConfig: { fileName: "tsconfig.json" },
    enhancedResolveOptions: {
      extensions: [".ts", ".tsx", ".js", ".jsx", ".json"],
    },
  },
};
