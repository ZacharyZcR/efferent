const pause = document.querySelector(".sequence button");
const arm = document.querySelector(".scene object");
const reduced = matchMedia("(prefers-reduced-motion: reduce)");

function updateMotion() {
  pause.hidden = reduced.matches || !arm.contentDocument;
  setPaused(false);
}

function setPaused(paused) {
  arm.contentDocument?.documentElement.classList.toggle("paused", paused);
  pause.parentElement.classList.toggle("paused", paused);
  pause.setAttribute("aria-pressed", String(paused));
}

window.addEventListener("load", updateMotion);
reduced.addEventListener("change", updateMotion);
pause.addEventListener("click", () => setPaused(pause.getAttribute("aria-pressed") !== "true"));

for (const tabs of document.querySelectorAll(".tabs")) {
  const demos = tabs.querySelectorAll("button");

  const showDemo = (button) => {
    for (const tab of demos) {
      const panel = document.getElementById(tab.getAttribute("aria-controls"));
      tab.setAttribute("aria-pressed", String(tab === button));
      panel.hidden = tab !== button;
      if (panel.hidden) panel.querySelector("video")?.pause();
    }
  };

  for (const button of demos) {
    button.addEventListener("click", () => showDemo(button));
  }
  showDemo(demos[0]);
  tabs.hidden = false;
}
