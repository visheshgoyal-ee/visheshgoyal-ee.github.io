(function () {
  var overlay = document.createElement('div');
  overlay.className = 'lb-overlay';
  overlay.setAttribute('role', 'dialog');
  overlay.setAttribute('aria-modal', 'true');
  overlay.setAttribute('aria-label', 'Enlarged figure viewer');
  overlay.innerHTML = '<button class="lb-close" type="button" aria-label="Close">&times;</button><div class="lb-content"></div>';
  document.body.appendChild(overlay);

  var content = overlay.querySelector('.lb-content');
  var closeBtn = overlay.querySelector('.lb-close');

  function close() {
    overlay.classList.remove('open');
    content.innerHTML = '';
    document.body.style.overflow = '';
  }

  document.addEventListener('click', function (e) {
    var img = e.target.closest('.figure img');
    if (img) {
      e.preventDefault();
      var clone = document.createElement('img');
      clone.src = img.currentSrc || img.src;
      clone.alt = img.alt || '';
      content.innerHTML = '';
      content.appendChild(clone);
      overlay.classList.add('open');
      document.body.style.overflow = 'hidden';
      return;
    }
    var svg = e.target.closest('.figure svg');
    if (svg) {
      e.preventDefault();
      var svgClone = svg.cloneNode(true);
      svgClone.style.width = 'min(92vw, 1100px)';
      svgClone.style.height = 'auto';
      content.innerHTML = '';
      content.appendChild(svgClone);
      overlay.classList.add('open');
      document.body.style.overflow = 'hidden';
      return;
    }
    if (e.target === overlay || e.target === closeBtn) close();
  });

  document.addEventListener('keydown', function (e) {
    if (e.key === 'Escape' && overlay.classList.contains('open')) close();
  });
})();
