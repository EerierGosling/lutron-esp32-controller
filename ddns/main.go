package main

import (
	"io"
	"net/http"
	"os"
	"strings"
)

func read(f string) string { b, _ := os.ReadFile(f); return strings.TrimSpace(string(b)) }

func main() {
	http.HandleFunc("/update-ip", func(w http.ResponseWriter, r *http.Request) {
		if r.Method != "POST" || r.URL.Query().Get("pwd") != read("update-token.txt") {
			http.Error(w, "no", 403)
			return
		}
		b, _ := io.ReadAll(io.LimitReader(r.Body, 100))
		os.WriteFile("current-ip.txt", []byte(strings.TrimSpace(string(b))), 0644)
	})
	http.HandleFunc("/redir", func(w http.ResponseWriter, r *http.Request) {
		if r.URL.Query().Get("pwd") != read("read-token.txt") {
			http.Error(w, "no", 403)
			return
		}
		http.Redirect(w, r, "http://"+read("current-ip.txt"), 302)
	})
	http.ListenAndServe("127.0.0.1:8099", nil)
}
