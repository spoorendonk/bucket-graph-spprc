/* Show a {pcode} block's LaTeX source when pseudocode.js cannot typeset it,
   instead of leaving the block hidden. sphinxcontrib-pseudocode's per-page
   autorenderer, which loads after this file, calls pseudocode.renderElement
   once per block; a throw (no MathJax, pseudocode.js missing, a parse error)
   would otherwise stop it, leaving that block and every later one hidden. */
(function () {
  "use strict";
  var lib = window.pseudocode || (window.pseudocode = {});
  var render = lib.renderElement;
  lib.renderElement = function (elem, options) {
    try {
      if (typeof render !== "function") {
        throw new Error("pseudocode.js did not load");
      }
      return render.call(lib, elem, options);
    } catch (err) {
      console.error("pseudocode: cannot typeset a block, showing its LaTeX source", err);
      if (elem instanceof Element) {
        elem.style.display = "";
        elem.classList.add("pseudocode-source");
      }
    }
  };
})();
