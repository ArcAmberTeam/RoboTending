import { useEffect, useId, useRef } from "react";
import { Button } from "./button";
import "./lib/notice-dialog.css";

export interface Notice {
  title: string;
  message: string;
}

export function NoticeDialog({ notice, onClose }: { notice?: Notice; onClose: () => void }) {
  const dialog = useRef<HTMLDialogElement>(null);
  const titleId = useId();
  const messageId = useId();
  useEffect(() => {
    const element = dialog.current;
    if (notice && !element?.open) element?.showModal();
    else if (!notice && element?.open) element.close();
  }, [notice]);

  return <dialog ref={dialog} className="notice-dialog" role="alertdialog"
    aria-labelledby={titleId} aria-describedby={messageId}
    onCancel={(event) => { event.preventDefault(); onClose(); }}>
    <h2 id={titleId}>{notice?.title}</h2>
    <p id={messageId}>{notice?.message}</p>
    <div className="notice-dialog-actions"><Button type="button" autoFocus onClick={onClose}>知道了</Button></div>
  </dialog>;
}
