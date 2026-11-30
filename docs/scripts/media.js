(function () {
  // Short explanatory videos: play only while on screen, with a small play/pause chip instead of
  // native controls (which would cover the animations). Posters show a meaningful frame, so with
  // reduced motion the videos wait for the viewer to press play.
  const videos = document.querySelectorAll("video[data-autoplay]");
  if (!videos.length) return;

  const reduceMotion = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const icons = {
    play: '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M4 2.5v11l9-5.5z"/></svg>',
    pause: '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M3.5 2.5h3v11h-3zM9.5 2.5h3v11h-3z"/></svg>'
  };

  function play(video) {
    const result = video.play();
    if (result && result.catch) result.catch(() => {});
  }

  videos.forEach((video) => {
    // Videos with native controls (the robot footage, which has sound) only get play-on-visible.
    if (video.controls) {
      video.addEventListener("play", () => {
        video.dataset.userPaused = "";
      });
      video.addEventListener("pause", () => {
        if (video.dataset.autoPaused === "true") {
          video.dataset.autoPaused = "";
        } else {
          video.dataset.userPaused = "true";
        }
      });
      return;
    }

    const button = document.createElement("button");
    button.type = "button";
    button.className = "media-toggle";

    video.parentElement.classList.add("has-media-toggle");
    video.parentElement.appendChild(button);

    const sync = () => {
      const paused = video.paused;
      button.innerHTML = (paused ? icons.play : icons.pause) + `<span>${paused ? "Play" : "Pause"}</span>`;
      button.setAttribute("aria-label", paused ? "Play animation" : "Pause animation");
    };

    const toggle = () => {
      if (video.paused) {
        play(video);
      } else {
        video.pause();
      }
    };

    button.addEventListener("click", toggle);
    video.addEventListener("click", toggle);
    video.addEventListener("play", () => {
      video.dataset.userPaused = "";
      sync();
    });
    video.addEventListener("pause", () => {
      if (video.dataset.autoPaused === "true") {
        video.dataset.autoPaused = "";
      } else {
        video.dataset.userPaused = "true";
      }
      sync();
    });
    sync();
  });

  if (reduceMotion || !("IntersectionObserver" in window)) return;

  const observer = new IntersectionObserver(
    (entries) => {
      entries.forEach((entry) => {
        const video = entry.target;
        if (entry.isIntersecting) {
          if (video.dataset.userPaused !== "true") play(video);
        } else if (!video.paused) {
          video.dataset.autoPaused = "true";
          video.pause();
        }
      });
    },
    { threshold: 0.6 }
  );

  videos.forEach((video) => observer.observe(video));
})();
