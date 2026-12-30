.PHONY: all watch arxiv clean

all:
	latexmk -pdf -interaction=nonstopmode -halt-on-error main.tex

watch:
	latexmk -pdf -pvc -interaction=nonstopmode main.tex

# Writes arxiv.tar.gz, the source upload for arXiv.
arxiv: all
	./make-arxiv.sh

# Keeps main.pdf, which is in the repository.
clean:
	latexmk -c main.tex
	rm -rf main.bbl arxiv arxiv.tar.gz
