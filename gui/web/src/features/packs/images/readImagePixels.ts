// backdrop pixels, for locating the field inside the image.
//
// every accepted backdrop source is same-origin: a bundled render, a path the
// app serves, or an embedded picture. Drawing one to a canvas and reading it
// back is therefore always permitted. A cross-origin image would taint the
// canvas and make getImageData throw, which is part of why fieldImageSourceIssue
// does not accept one.

export interface Pixels {
  data: Uint8ClampedArray;
  width: number;
  height: number;
}

function load(src: string): Promise<HTMLImageElement> {
  return new Promise((resolve, reject) => {
    const img = new Image();
    img.onload = () => resolve(img);
    img.onerror = () => reject(new Error("Could not read that picture."));
    img.src = src;
  });
}

/** the picture's pixels, or a reason it cannot be read. */
export async function readImagePixels(src: string): Promise<Pixels> {
  const img = await load(src);
  const c = document.createElement("canvas");
  c.width = img.naturalWidth;
  c.height = img.naturalHeight;
  const ctx = c.getContext("2d");
  if (!ctx) throw new Error("Could not read that picture.");
  ctx.drawImage(img, 0, 0);
  return ctx.getImageData(0, 0, c.width, c.height);
}
