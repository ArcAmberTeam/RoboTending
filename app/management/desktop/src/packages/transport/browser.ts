import type { ManagerAPI } from "../contracts";

async function request<T>(path: string, body?: unknown): Promise<T> {
  const response = await fetch(`/api/v1/${path}`, {
    method: body === undefined ? "GET" : "POST",
    headers: { "Content-Type": "application/json", "X-RT-Manager": "browser-dev" },
    body: body === undefined ? undefined : JSON.stringify(body),
    signal: AbortSignal.timeout(100_000),
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error ?? `管理请求失败 (${response.status})`);
  return result as T;
}

export const browserAPI: ManagerAPI = {
  status: () => request("status"),
  execute: (action) => request(`actions/${action}`, {}),
  operator: (operation) => request("operator", operation),
};
