#pragma once
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <map>
#include <stdexcept>

struct CsvTable {
	std::vector<std::string> header;
	std::vector<std::vector<double>> rows;
	std::map<std::string, int> col;

	double at(size_t r, const std::string &name) const { return rows[r][col.at(name)]; }

	/* the reference CSVs are written by Python's csv module with CRLF line ends */
	static void strip_cr(std::string &s) { while (!s.empty() && (s.back() == '\r' || s.back() == '\n')) { s.pop_back(); } }

	static CsvTable load(const std::string &path)
	{
		CsvTable t;
		std::ifstream f(path);

		if (!f) { throw std::runtime_error("cannot open " + path); }

		std::string line;
		std::getline(f, line);
		strip_cr(line);
		{
			std::stringstream ss(line);
			std::string c;

			while (std::getline(ss, c, ',')) { t.col[c] = (int)t.header.size(); t.header.push_back(c); }
		}

		while (std::getline(f, line)) {
			strip_cr(line);

			if (line.empty()) { continue; }

			std::vector<double> row;
			std::stringstream ss(line);
			std::string c;

			while (std::getline(ss, c, ',')) { row.push_back(std::stod(c)); }

			t.rows.push_back(row);
		}

		return t;
	}
};
