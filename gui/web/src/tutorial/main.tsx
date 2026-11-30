const url = new URL("./", window.location.href);
const lesson = new URLSearchParams(window.location.search).get("lesson");
if (lesson) url.searchParams.set("lesson", lesson);
else url.searchParams.set("learn", "1");
window.location.replace(url);
