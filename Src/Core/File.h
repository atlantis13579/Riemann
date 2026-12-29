#pragma once

#include "stdio.h"
#include <assert.h>
#include <vector>

#if defined(__linux__) && !defined(__android__)
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/mman.h>
#endif

namespace Riemann
{
	class IBinaryData
	{
	public:
		virtual ~IBinaryData() {};
		virtual unsigned char* GetData() = 0;
		virtual const unsigned char* GetData() const = 0;
		virtual size_t GetSize() const = 0;
	};

	class MemoryFile : public IBinaryData
	{
	public:
		MemoryFile(const char* filename)
		{
			FILE* file = fopen(filename, "rb");
			if (file)
			{
				if (fseek(file, 0, SEEK_END) == 0)
				{
					long len = ftell(file);
					fseek(file, 0, SEEK_SET);

					if (len > 0)
					{
						size_t size = static_cast<size_t>(len);
						buffer_.resize(size);
						size_t read_bytes = fread(buffer_.data(), 1, size, file);
						if (read_bytes < size)
						{
							buffer_.resize(read_bytes);
						}
					}
				}
				fclose(file);
			}
		}

		virtual ~MemoryFile() override final
		{
		}

		virtual unsigned char* GetData() override final
		{
			return buffer_.data();
		}

		virtual const unsigned char* GetData() const override final
		{
			return buffer_.data();
		}

		virtual size_t GetSize() const override final
		{
			return buffer_.size();
		}

	private:
		std::vector<unsigned char>	buffer_;
	};

	template<int AlignSize>
	class MemoryFileAligned : public IBinaryData
	{
	public:
		MemoryFileAligned(const char* filename, size_t offset = 0) : data_(nullptr), size_(0)
		{
			FILE* file = fopen(filename, "rb");
			if (file)
			{
				if (fseek(file, 0, SEEK_END) == 0)
				{
					long len = ftell(file);
					fseek(file, 0, SEEK_SET);

					if (len > 0 && static_cast<size_t>(len) > offset)
					{
						size_ = static_cast<size_t>(len) - offset;

						const int AlignSize1 = AlignSize - 1;
						buffer_.resize(size_ + AlignSize1);
						unsigned char* aligned_data = AlignPointer(buffer_.data());
						fseek(file, static_cast<long>(offset), SEEK_SET);
						size_t read_bytes = fread(aligned_data, 1, size_, file);
						size_ = read_bytes;
						data_ = aligned_data;
					}
				}
				fclose(file);
			}
		}

		MemoryFileAligned(const MemoryFileAligned& rhs) : data_(nullptr), size_(rhs.size_)
		{
			if (rhs.size_ > 0 && rhs.data_ != nullptr)
			{
				const int AlignSize1 = AlignSize - 1;
				buffer_.resize(size_ + AlignSize1);
				data_ = AlignPointer(buffer_.data());
				for (size_t i = 0; i < size_; ++i)
				{
					data_[i] = rhs.data_[i];
				}
			}
		}

		MemoryFileAligned& operator=(const MemoryFileAligned& rhs)
		{
			if (this != &rhs)
			{
				data_ = nullptr;
				size_ = rhs.size_;
				buffer_.clear();
				if (rhs.size_ > 0 && rhs.data_ != nullptr)
				{
					const int AlignSize1 = AlignSize - 1;
					buffer_.resize(size_ + AlignSize1);
					data_ = AlignPointer(buffer_.data());
					for (size_t i = 0; i < size_; ++i)
					{
						data_[i] = rhs.data_[i];
					}
				}
			}
			return *this;
		}

		MemoryFileAligned(MemoryFileAligned&& rhs) : data_(rhs.data_), size_(rhs.size_), buffer_(std::move(rhs.buffer_))
		{
			rhs.data_ = nullptr;
			rhs.size_ = 0;
		}

		MemoryFileAligned& operator=(MemoryFileAligned&& rhs)
		{
			if (this != &rhs)
			{
				data_ = rhs.data_;
				size_ = rhs.size_;
				buffer_ = std::move(rhs.buffer_);
				rhs.data_ = nullptr;
				rhs.size_ = 0;
			}
			return *this;
		}

		virtual ~MemoryFileAligned() override final
		{
			data_ = nullptr;
			size_ = 0;
			buffer_.clear();
		}

		virtual unsigned char* GetData() override final
		{
			return data_;
		}

		virtual const unsigned char* GetData() const override final
		{
			return data_;
		}

		virtual size_t GetSize() const override final
		{
			return size_;
		}

	private:
		static unsigned char* AlignPointer(unsigned char* ptr)
		{
			const size_t AlignSize1 = static_cast<size_t>(AlignSize - 1);
			return reinterpret_cast<unsigned char*>(
				(reinterpret_cast<size_t>(ptr) + AlignSize1) & ~AlignSize1
				);
		}

		unsigned char* data_;
		size_t size_;

		std::vector<unsigned char>	buffer_;
	};

#if defined(__linux__) && !defined(__android__)
	class MmapFile : public IBinaryData
	{
	public:
		MmapFile(const char* filename) : addr_(nullptr), size_(0), aligned_data_(nullptr)
		{
			int fd = open(filename, O_RDONLY);
			if (fd == -1)
			{
				return;
			}

			struct stat st;
			if (fstat(fd, &st) != 0)
			{
				close(fd);
				return;
			}
			size_ = st.st_size;
			if (size_ == 0)
			{
				close(fd);
				return;
			}

			void* mapped = mmap(nullptr, size_, PROT_READ, MAP_PRIVATE, fd, 0);
			if (mapped == MAP_FAILED)
			{
				size_ = 0;
				close(fd);
				return;
			}
			addr_ = reinterpret_cast<unsigned char*>(mapped);

			unsigned char* aligned_data = reinterpret_cast<unsigned char*>(
				(reinterpret_cast<size_t>(addr_) + 127) & ~static_cast<size_t>(127)
				);
			assert(aligned_data == addr_);
			aligned_data_ = aligned_data;

			close(fd);
		}

		MmapFile(const MmapFile&) = delete;
		MmapFile& operator=(const MmapFile&) = delete;

		virtual ~MmapFile() override final
		{
			if (addr_)
			{
				munmap(addr_, size_);
				addr_ = nullptr;
			}
			aligned_data_ = nullptr;
			size_ = 0;
		}

		virtual unsigned char* GetData() override final
		{
			return aligned_data_;
		}

		virtual const unsigned char* GetData() const override final
		{
			return aligned_data_;
		}

		virtual size_t GetSize() const override final
		{
			return size_;
		}

	private:
		unsigned char* addr_;
		size_t size_;

		unsigned char* aligned_data_;
	};
#endif

	class IFile
	{
	public:
		virtual ~IFile() {};
		virtual bool	IsLoaded() const = 0;
		virtual void	Close() = 0;
		virtual size_t	Tell() const = 0;
		virtual size_t	Read(void *buf, size_t size) = 0;
		virtual size_t	Write(const void* buf, size_t size) = 0;
	};

	class FileReader : public IFile
	{
	public:
		FileReader(const char* filename): fp_(nullptr), size_(0)
		{
			fp_ = fopen(filename, "rb");
			if (fp_)
			{
				if (fseek(fp_, 0, SEEK_END) == 0)
				{
					long len = ftell(fp_);
					if (len > 0)
					{
						size_ = static_cast<size_t>(len);
					}
				}
				fseek(fp_, 0, SEEK_SET);
			}
		}

		FileReader(const FileReader&) = delete;
		FileReader& operator=(const FileReader&) = delete;

		virtual ~FileReader() override final
		{
			Close();
		}

		virtual bool	IsLoaded() const override final
		{
			return fp_ != nullptr;
		}

		virtual void	Close() override final
		{
			if (fp_)
			{
				fclose(fp_);
				fp_ = nullptr;
			}
		}

		virtual size_t	Tell() const override final
		{
			if (!fp_)
			{
				return 0;
			}
			long pos = ftell(fp_);
			return pos >= 0 ? static_cast<size_t>(pos) : 0;
		}

		virtual size_t	Read(void* buf, size_t size) override final
		{
			return fp_ ? fread(buf, 1, size, fp_) : 0;
		}

		virtual size_t	Write(const void* buf, size_t size) override final
		{
			(void)buf;
			(void)size;
			return 0;
		}

		void	Seek(size_t offset)
		{
			if (fp_)
			{
				fseek(fp_, (long int)offset, SEEK_SET);
			}
		}

		size_t	GetFileSize() const
		{
			return size_;
		}

	protected:
		FILE	*fp_;
		size_t	size_;
	};

	class FileWriter : public IFile
	{
	public:
		explicit FileWriter(const char* filename) : fp_(nullptr)
		{
			fp_ = fopen(filename, "wb");
		}

		FileWriter(const FileWriter&) = delete;
		FileWriter& operator=(const FileWriter&) = delete;

		virtual ~FileWriter() override final
		{
			Close();
		}

		virtual bool	IsLoaded() const override final
		{
			return fp_ != nullptr;
		}

		virtual void	Close() override final
		{
			if (fp_)
			{
				fclose(fp_);
				fp_ = nullptr;
			}
		}

		virtual size_t	Tell() const override final
		{
			if (!fp_)
			{
				return 0;
			}
			long pos = ftell(fp_);
			return pos >= 0 ? static_cast<size_t>(pos) : 0;
		}

		virtual size_t	Read(void* buf, size_t size) override final
		{
			(void)buf;
			(void)size;
			return 0;
		}

		virtual size_t	Write(const void* buf, size_t size) override final
		{
			if (fp_)
			{
				return fwrite(buf, 1, size, fp_);
			}
			return 0;
		}

	protected:
		FILE*	fp_;
	};
}
