(() => {
  const storageKey = "pi_upper_learning_progress_v1";
  const boxes = [...document.querySelectorAll("input[data-progress]")];
  const bar = document.querySelector("#progressBar");
  const text = document.querySelector("#progressText");

  // 只保存章节勾选状态；正文仍从 Markdown 打开，避免门户维护第二份知识库。
  const saved = JSON.parse(localStorage.getItem(storageKey) || "{}");
  boxes.forEach((box) => { box.checked = Boolean(saved[box.dataset.progress]); });

  function updateProgress() {
    const done = boxes.filter((box) => box.checked).length;
    const percent = boxes.length ? Math.round(done / boxes.length * 100) : 0;
    if (bar) bar.style.width = `${percent}%`;
    if (text) text.textContent = `已完成 ${done}/${boxes.length} 章（${percent}%）`;
    const state = Object.fromEntries(boxes.map((box) => [box.dataset.progress, box.checked]));
    localStorage.setItem(storageKey, JSON.stringify(state));
  }
  boxes.forEach((box) => box.addEventListener("change", updateProgress));
  updateProgress();

  // 自测按钮只反馈本题结果，不把答案上传，也不依赖网络资源。
  document.querySelectorAll(".quiz").forEach((quiz) => {
    const answer = quiz.dataset.answer;
    const result = quiz.querySelector(".quiz-result");
    quiz.querySelectorAll("button[data-choice]").forEach((button) => {
      button.addEventListener("click", () => {
        const correct = button.dataset.choice === answer;
        result.textContent = correct ? "回答正确：回到对应章节解释原因。" : "再想想：先查对应源码和公式。";
        result.style.color = correct ? "#18794e" : "#a33a2b";
      });
    });
  });
})();
