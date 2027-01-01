// Opens figure images full screen. Without JS the links still open the image itself.
(() => {
  const links = document.querySelectorAll('.zoom');
  if (!links.length || !window.HTMLDialogElement) return;

  const viewer = document.createElement('dialog');
  viewer.className = 'viewer';
  viewer.innerHTML = '<button class="link" type="button">Close</button><img alt="" />';
  document.body.append(viewer);
  const image = viewer.querySelector('img');

  links.forEach((link) => link.addEventListener('click', (e) => {
    if (e.metaKey || e.ctrlKey || e.shiftKey) return;
    e.preventDefault();
    image.src = link.href;
    image.alt = link.querySelector('img').alt;
    viewer.setAttribute('aria-label', image.alt);
    viewer.showModal();
  }));

  viewer.addEventListener('click', () => viewer.close());
  viewer.addEventListener('close', () => image.removeAttribute('src'));
})();
