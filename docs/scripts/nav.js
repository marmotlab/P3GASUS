(function () {
  // Sticky navigation: the header turns solid once the teaser has scrolled away, and the link for the
  // section in view is marked as current (and scrolled into view when the links overflow on phones).
  const header = document.querySelector(".site-header");
  if (!header) return;

  const teaser = document.querySelector(".teaser");
  const linkBar = header.querySelector(".nav-links");
  const links = Array.from(header.querySelectorAll('.nav-links a[href^="#"]'))
    .map((link) => ({ link, section: document.getElementById(link.getAttribute("href").slice(1)) }))
    .filter((item) => item.section);

  let current = null;
  let queued = false;

  function setCurrent(item) {
    if (item === current) return;
    current = item;
    links.forEach(({ link }) => {
      const on = item && link === item.link;
      link.classList.toggle("is-current", on);
      if (on) link.setAttribute("aria-current", "location");
      else link.removeAttribute("aria-current");
    });
    if (item && linkBar.scrollWidth > linkBar.clientWidth) {
      const bar = linkBar.getBoundingClientRect();
      const box = item.link.getBoundingClientRect();
      const left = linkBar.scrollLeft + (box.left - bar.left) - (bar.width - box.width) / 2;
      linkBar.scrollTo({ left: Math.max(0, left), behavior: "smooth" });
    }
  }

  function update() {
    queued = false;
    const headerHeight = header.offsetHeight;
    header.classList.toggle("is-solid", !teaser || teaser.getBoundingClientRect().bottom <= headerHeight + 1);

    // The current section is the linked one that spans a line 35% down the viewport (below the header).
    const line = headerHeight + (window.innerHeight - headerHeight) * 0.35;
    let found = null;
    links.forEach((item) => {
      const box = item.section.getBoundingClientRect();
      if (box.top <= line && box.bottom > line) found = item;
    });
    if (window.innerHeight + window.scrollY >= document.documentElement.scrollHeight - 2) {
      found = links[links.length - 1] || found;
    }
    setCurrent(found);
  }

  function queue() {
    if (queued) return;
    queued = true;
    requestAnimationFrame(update);
  }

  window.addEventListener("scroll", queue, { passive: true });
  window.addEventListener("resize", queue);
  update();
})();
