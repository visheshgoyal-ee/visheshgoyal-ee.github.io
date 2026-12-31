(() => {
  const imgs = document.querySelectorAll('.prose .figure img');
  if (!imgs.length) return;
  const bd = document.createElement('div');
  bd.className = 'lb-backdrop';
  bd.innerHTML = '<button class="lb-close" aria-label="Close zoom">&times;</button><img alt="" /><div class="lb-cap"></div>';
  document.body.appendChild(bd);
  const lbImg = bd.querySelector('img');
  const lbCap = bd.querySelector('.lb-cap');
  const close = () => bd.classList.remove('open');
  bd.addEventListener('click', (e) => { if (e.target === bd || e.target.classList.contains('lb-close')) close(); });
  document.addEventListener('keydown', (e) => { if (e.key === 'Escape') close(); });
  imgs.forEach((img) => {
    img.title = 'Click to zoom';
    img.addEventListener('click', () => {
      lbImg.src = img.src;
      lbImg.alt = img.alt;
      const fig = img.closest('figure');
      lbCap.textContent = fig && fig.querySelector('figcaption') ? fig.querySelector('figcaption').textContent : img.alt;
      bd.classList.add('open');
    });
  });
})();
