// pptxgenjs 3.12 writes a paragraph-properties block (<a:pPr>) before EVERY text run, so a paragraph that mixes
// a bold lead-in with plain text ends up with a second <a:pPr> after its first run. That is outside the DrawingML
// schema (pPr may only open a paragraph): LibreOffice then drops the bullet and its indent, and PowerPoint may
// offer to repair the file. This keeps only the first <a:pPr> of each paragraph.
//
// Use:   await require('./fix_pptx_paragraphs')(pptxPath)
const fs = require('fs');
const JSZip = require('jszip');

const STRAY = /(<\/a:r>|<a:br\/>)<a:pPr\b[^>]*?(?:\/>|>.*?<\/a:pPr>)/g;

module.exports = async function fixParagraphs(file) {
  const zip = await JSZip.loadAsync(fs.readFileSync(file));
  let removed = 0;
  for (const name of Object.keys(zip.files).filter((n) => /^ppt\/slides\/slide\d+\.xml$/.test(n))) {
    const xml = await zip.file(name).async('string');
    const out = xml.replace(STRAY, (m, closer) => { removed++; return closer; });
    if (out !== xml) zip.file(name, out);
  }
  if (removed) fs.writeFileSync(file, await zip.generateAsync({ type: 'nodebuffer', compression: 'DEFLATE' }));
  return removed;
};
