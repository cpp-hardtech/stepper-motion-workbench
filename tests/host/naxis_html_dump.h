// naxis_html_dump.h — optional HTML trace viewer for the FasNAxis PC tests.
//
// Test-only. Not included from src/FasNAxis.h; pulled in by test_26.cpp only
// under -DFAS_NAXIS_TRACE. It copies the checked-in static page
// tests/host/viewer_template.html (a <pre id="trace"> placeholder) and
// embeds the same (t, x, y) samples the gnuplot file already carries, writing
// tests/host/tests/out/<fixture>.html. Without the macro the file is not
// created and src/FasNAxis.h has no viewer include.
//
// Protocol:
//   NaxisHtmlDump html("F5", "FasNAxis F5 square 1600 Linear");
//   for (sample s in run) html.row(s.t, s.x, s.y);
//   if (!html.finish()) report_write_error();
//
#ifndef NAXIS_HTML_DUMP_H
#define NAXIS_HTML_DUMP_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Root of the viewer assets for a manual trace run from the repository root.
#ifndef NAXIS_HTML_ROOT
#define NAXIS_HTML_ROOT "tests/host"
#endif

class NaxisHtmlDump {
 public:
  NaxisHtmlDump(const char* fixture, const char* title)
      : template_buf(NULL),
        rows_buf(NULL),
        rows_len(0),
        n_rows(0),
        open(false) {
    snprintf(out_path, sizeof(out_path), "%s/tests/out/%s.html",
             NAXIS_HTML_ROOT, fixture);
    snprintf(title_buf, sizeof(title_buf), "%s", title);
    rows_buf = (char*)malloc(NAXIS_HTML_MAX_BYTES);
    if (rows_buf == NULL) {
      return;
    }
    char tpl_path[256];
    snprintf(tpl_path, sizeof(tpl_path), "%s/viewer_template.html",
             NAXIS_HTML_ROOT);
    FILE* tpl = fopen(tpl_path, "r");
    if (tpl == NULL) {
      return;
    }
    size_t len = 0;
    fseek(tpl, 0, SEEK_END);
    len = ftell(tpl);
    fseek(tpl, 0, SEEK_SET);
    if (len > 0) {
      template_buf = (char*)malloc(len + 1);
      if (template_buf != NULL) {
        size_t got = fread(template_buf, 1, len, tpl);
        template_buf[got] = 0;
        open = true;
      }
    }
    fclose(tpl);
  }

  // One (t, x, y) row, the same columns the gnuplot data heredoc carries.
  void row(double t, double x, double y) {
    if (!open || n_rows >= NAXIS_HTML_MAX_ROWS) {
      return;
    }
    char line[128];
    int w = snprintf(line, sizeof(line), "%.6f %.6f %.6f\n", t, x, y);
    if (w < 0 || (size_t)w >= sizeof(line)) {
      return;
    }
    if (rows_len + (size_t)w > NAXIS_HTML_MAX_BYTES) {
      return;
    }
    memcpy(rows_buf + rows_len, line, (size_t)w);
    rows_len += (size_t)w;
    n_rows++;
  }

  // One (t, x, y, z) row for 3-axis fixtures (Step 14). Z is appended as the
  // third sample column; the viewer template renders the raw text unchanged.
  void row(double t, double x, double y, double z) {
    if (!open || n_rows >= NAXIS_HTML_MAX_ROWS) {
      return;
    }
    char line[160];
    int w = snprintf(line, sizeof(line), "%.6f %.6f %.6f %.6f\n", t, x, y, z);
    if (w < 0 || (size_t)w >= sizeof(line)) {
      return;
    }
    if (rows_len + (size_t)w > NAXIS_HTML_MAX_BYTES) {
      return;
    }
    memcpy(rows_buf + rows_len, line, (size_t)w);
    rows_len += (size_t)w;
    n_rows++;
  }

  // Fill the title placeholders and the template's <pre id="trace">.
  [[nodiscard]] bool finish() {
    if (!open) {
      return false;
    }
    const char* open_tag = "<pre id=\"trace\">";
    const char* close_tag = "</pre>";
    char* at = strstr(template_buf, open_tag);
    if (at == NULL) {
      return false;
    }
    char* after = at + strlen(open_tag);
    char* end = strstr(after, close_tag);
    if (end == NULL) {
      return false;
    }
    FILE* f = fopen(out_path, "w");
    if (f == NULL) {
      return false;
    }
    const char title_placeholder[] = "{{TRACE_TITLE}}";
    const char* header = template_buf;
    const char* marker = strstr(header, title_placeholder);
    while (marker != NULL && marker < after) {
      fwrite(header, 1, (size_t)(marker - header), f);
      writeTitle(f);
      header = marker + sizeof(title_placeholder) - 1;
      marker = strstr(header, title_placeholder);
    }
    fwrite(header, 1, (size_t)(after - header), f);
    fwrite(rows_buf, 1, rows_len, f);
    fputs(end, f);
    const bool write_ok = ferror(f) == 0;
    const bool close_ok = fclose(f) == 0;
    free(template_buf);
    template_buf = NULL;
    open = false;
    return write_ok && close_ok;
  }

  ~NaxisHtmlDump() {
    free(template_buf);
    free(rows_buf);
  }

  int rows_written() const { return n_rows; }

 private:
  void writeTitle(FILE* f) const {
    const char* title = title_buf[0] != '\0' ? title_buf : "FasNAxis trace";
    for (; *title != '\0'; ++title) {
      switch (*title) {
        case '&':
          fputs("&amp;", f);
          break;
        case '<':
          fputs("&lt;", f);
          break;
        case '>':
          fputs("&gt;", f);
          break;
        default:
          fputc((unsigned char)*title, f);
          break;
      }
    }
  }

  static const int NAXIS_HTML_MAX_ROWS = 200000;
  static const size_t NAXIS_HTML_MAX_BYTES = (size_t)NAXIS_HTML_MAX_ROWS * 128;
  char out_path[128];
  char title_buf[128];
  char* template_buf;
  char* rows_buf;
  size_t rows_len;
  int n_rows;
  bool open;
};

// The out/ directory is git-ignored, so it does not exist on a fresh checkout.
// Create it before the dumps try to write (test-only; PC target).
inline void naxis_ensure_html_out_dir() {
  system("mkdir -p \"" NAXIS_HTML_ROOT "/tests/out\"");
}

#endif /* NAXIS_HTML_DUMP_H */
